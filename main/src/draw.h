#ifndef DWAR_H
#define DWAR_H

#include <Arduino.h>
#include <FreeRTOS.h>
#include "device/screen.h"
#include "shared_val.h"
#include "probe/heimann_driver.hpp"
#include "colormap.h"
#include "device/bat.h"

// 温度单位转换
inline float display_temp(float celsius){
   return flag_fahrenheit ? (celsius * 9.0f / 5.0f + 32.0f) : celsius;
}

// ================= 布局 =================
// 横屏坐标（rotation 1：280x240）：
//   左侧热图：UI_IMG_X..+216, UI_IMG_Y..+216（离左边 26px，避开圆角屏幕裁切）
//   右侧竖条：x = UI_INFO_X..UI_INFO_X+30，y = 44..182（远离四角圆弧）
#define VIEW_W        UI_IMG_W
#define VIEW_H        UI_IMG_H
#define IMG_X         UI_IMG_X
#define IMG_Y         UI_IMG_Y
#define INFO_X        UI_INFO_X
#define INFO_Y_TOP    46

// 整帧 16bit 显存（216x216 RGB565）：先在内存里算完，再一次性 DMA 推到屏幕，
// 避免逐行边算边刷造成锯齿状刷新条纹
static uint16_t fb16[VIEW_W * VIEW_H] __attribute__((aligned(4)));

// 先以 12bit（0..4095）保存归一化温度，再插值，最后才映射到 180 色伪彩；
// 避免旧流程“温度 -> 180 色索引 -> 插值”提前损失层次和产生颜色伪影。
static uint16_t map_pixel[32][32] = {0};
float ft_point = 0.0f;      // 光标处温度（摄氏度）
int cursor_x = UI_IMG_X + UI_IMG_W / 2;  // 光标屏幕坐标（rotation 1）
int cursor_y = UI_IMG_Y + UI_IMG_H / 2;

// 双三次（Catmull-Rom）重采样权重表
static uint8_t  bx_idx[VIEW_W][4];
static int16_t  bx_w[VIEW_W][4];
static uint8_t  by_idx[VIEW_H][4];
static int16_t  by_w[VIEW_H][4];
static bool resample_ready = false;

inline void make_cubic_taps(float f, int maxIdx, uint8_t idx[4], int16_t w[4]){
   if (f < 0.0f) f = 0.0f;
   if (f > (float)maxIdx) f = (float)maxIdx;
   int base = (int)f;
   float t = f - (float)base;
   float t2 = t * t, t3 = t2 * t;
   float wf[4];
   wf[0] = 0.5f * (-t3 + 2.0f * t2 - t);
   wf[1] = 0.5f * ( 3.0f * t3 - 5.0f * t2 + 2.0f);
   wf[2] = 0.5f * (-3.0f * t3 + 4.0f * t2 + t);
   wf[3] = 0.5f * ( t3 - t2);
   int sum = 0;
   for (int k = 0; k < 4; k++) {
      int ii = base - 1 + k;
      if (ii < 0) ii = 0;
      if (ii > maxIdx) ii = maxIdx;
      idx[k] = (uint8_t)ii;
      w[k] = (int16_t)lroundf(wf[k] * 256.0f);
      sum += w[k];
   }
   w[1] = (int16_t)(w[1] + (256 - sum)); // 保证权重和为 256
}

void init_resample_tables(){
   if (resample_ready) return;
   for (int dx = 0; dx < VIEW_W; dx++) {
      // 横向映射到 j: 0..31（32 个源像素铺满 216）
      float f = ((float)dx + 0.5f) * 32.0f / (float)VIEW_W - 0.5f;
      make_cubic_taps(f, 31, bx_idx[dx], bx_w[dx]);
   }
   for (int dy = 0; dy < VIEW_H; dy++) {
      // 纵向映射到 i: 0..29（30 个源像素铺满 216）
      float f = ((float)dy + 0.5f) * 30.0f / (float)VIEW_H - 0.5f;
      make_cubic_taps(f, 29, by_idx[dy], by_w[dy]);
   }
   resample_ready = true;
}

// 在高精度归一化温度场上做 Catmull-Rom 双三次采样
inline int sample_cubic(int tr, int dx){
   int32_t sum = 0;
   for (int a = 0; a < 4; a++) {
      int row = by_idx[tr][a];
      int wy  = by_w[tr][a];
      int32_t r = 0;
      for (int b = 0; b < 4; b++) {
         int col = bx_idx[dx][b];
         r += (int32_t)map_pixel[row][col] * (int32_t)bx_w[dx][b];
      }
      sum += r * wy;
   }
   int v = (sum >= 0) ? (int)((sum + 32768) >> 16) : -(int)(((-sum) + 32768) >> 16);
   if (v < 0) v = 0;
   if (v > 4095) v = 4095;
   return v;
}

// EDGE+：在保边滤波后的温度场上插值，并把结果限制在中心 2x2 源像素的
// 局部范围内，抑制普通 Catmull-Rom 在突变边缘产生的亮/暗振铃。
inline int sample_edge(int tr, int dx){
   int v = sample_cubic(tr, dx);
   int r0 = by_idx[tr][1], r1 = by_idx[tr][2];
   int c0 = bx_idx[dx][1], c1 = bx_idx[dx][2];
   int mn = map_pixel[r0][c0], mx = mn;
   int q = map_pixel[r0][c1]; if (q < mn) mn = q; if (q > mx) mx = q;
   q = map_pixel[r1][c0];     if (q < mn) mn = q; if (q > mx) mx = q;
   q = map_pixel[r1][c1];     if (q < mn) mn = q; if (q > mx) mx = q;
   if (v < mn) v = mn;
   if (v > mx) v = mx;
   return v;
}

inline uint16_t palette_from_q12(int v){
   if (v < 0) v = 0;
   if (v > 4095) v = 4095;
   return colormap[(v * 180) >> 12];
}

// 绘制十字
inline void draw_cross(int x, int y, int len){
   tft.drawLine(x - len/2, y, x + len/2, y, tft.color565(255, 255, 255));
   tft.drawLine(x, y-len/2, x, y+len/2,  tft.color565(255, 255, 255));

   tft.drawLine(x - len/4, y, x + len/4, y, tft.color565(0, 0, 0));
   tft.drawLine(x, y-len/4, x, y+len/4,  tft.color565(0, 0, 0));
}

// 点测温功能（rotation 1 坐标）
inline void show_local_temp(float num, int x, int y, int cursor_size){
   tft.setRotation(1);
   draw_cross(x, y, 8);
   static int shift_x, shift_y;
   if (x<140){shift_x=10;} else {shift_x=-60;}
   if (y<120){shift_y=10;} else {shift_y=-20;}
   tft.setTextSize(cursor_size);
   tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
   tft.setCursor(x+shift_x, y+shift_y);
   tft.printf("%.2f", num);
}

inline void show_local_temp(float num, int x, int y){
   show_local_temp(num, x, y, 2);
}

// 渲染整幅 216x216 图像并一次性刷到屏幕
void draw(){
   init_resample_tables();
   diag_stage = 22;

   // 1) 整帧直接渲染到 16bit 显存（不占用 SPI）
   // 显示方向为上下镜像，所以第 dy 行取重采样表的 (VIEW_H-1-dy) 行
   if (interp_mode != 0) {
      for (int dy = 0; dy < VIEW_H; dy++) {
         uint16_t *dst = &fb16[dy * VIEW_W];
         int tr = VIEW_H - 1 - dy;
         for (int dx = 0; dx < VIEW_W; dx++) {
            int v = (interp_mode == 2) ? sample_edge(tr, dx) : sample_cubic(tr, dx);
            dst[dx] = palette_from_q12(v);
         }
      }
   } else {
      for (int dy = 0; dy < VIEW_H; dy++) {
         uint16_t *dst = &fb16[dy * VIEW_W];
         int tr = VIEW_H - 1 - dy;
         int sy = (tr * 30) / VIEW_H; if (sy > 29) sy = 29;
         for (int dx = 0; dx < VIEW_W; dx++) {
            int sx = (dx * 32) / VIEW_W; if (sx > 31) sx = 31;
            dst[dx] = palette_from_q12(map_pixel[sy][sx]);
         }
      }
   }

   // 2) 一次性整帧 DMA 推送（约 93KB 连续数据，18ms 左右扫完，无逐行拼接锯齿）
   diag_stage = 23;
   tft.setRotation(1);
   tft.startWrite();
   tft.pushImageDMA(IMG_X, IMG_Y, VIEW_W, VIEW_H, fb16, fb16);
   tft.endWrite();
   diag_stage = 24;
}

// ================= 右侧 20px 极窄信息栏（3x5 点阵小字体） =================
// 屏幕 280 宽，热图 240x240 居中占 x=20..259，仅剩 x=260..279 共 20px 放信息，
// 常规 6px 宽字体放不下，因此自带 3x5 点阵字（数字/大写字母/%/./-/V），
// 先在内存小画布渲染整条 20x240，再一次性推到屏幕，避免逐像素刷新造成卡顿/闪烁。
#define INFO_STRIP_W 20
#define INFO_STRIP_H 240
static uint16_t infoStrip[INFO_STRIP_W * INFO_STRIP_H];

static uint8_t tiny_row(char c, int r){
   static const char glyph_chars[] = "0123456789.-%ABGIMNTVX ";
   static const uint8_t glyph[23][5] = {
      {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},
      {7,4,7,1,7},{7,4,7,5,7},{7,1,1,2,2},{7,5,7,5,7},{7,5,7,1,7},
      {0,0,0,0,2},{0,0,7,0,0},{5,1,2,4,5},
      {2,5,7,5,5},{6,5,6,5,6},{3,4,5,5,3},{7,2,2,2,7},{5,7,7,5,5},
      {5,7,7,7,5},{7,2,2,2,2},{5,5,5,5,2},{5,5,2,5,5},{0,0,0,0,0}
   };
   for (int i = 0; i < 23; i++) {
      if (glyph_chars[i] == c) return glyph[i][r];
   }
   return 0;
}

// 在 20px 宽的小画布上居中写一串 3x5 字符
static void tiny_text(int y, const char* s, uint16_t col){
   int n = (int)strlen(s);
   int wpx = n * 4 - 1;
   int x0 = (INFO_STRIP_W - wpx) / 2;
   if (x0 < 0) x0 = 0;
   for (int k = 0; k < n; k++) {
      char c = s[k];
      int cx = x0 + k * 4;
      for (int r = 0; r < 5; r++) {
         uint8_t bits = tiny_row(c, r);
         for (int b = 0; b < 3; b++) {
            if (bits & (4 >> b)) {
               int px = cx + b;
               int py = y + r;
               if (px >= 0 && px < INFO_STRIP_W && py >= 0 && py < INFO_STRIP_H) {
                  infoStrip[py * INFO_STRIP_W + px] = col;
               }
            }
         }
      }
   }
}

void draw_info_bar(float ft_max, float ft_min, float ft_avg){
   const uint16_t c_white = tft.color565(230, 238, 255);
   const uint16_t c_red   = tft.color565(255, 80, 80);
   const uint16_t c_blue  = tft.color565(90, 140, 255);
   const uint16_t c_mag   = tft.color565(230, 90, 255);
   const uint16_t c_green = tft.color565(60, 235, 140);
   const uint16_t c_cyan  = tft.color565(0, 220, 255);

   memset(infoStrip, 0, sizeof(infoStrip));
   char b[16];

   tiny_text(72, "MAX", c_red);
   snprintf(b, sizeof(b), "%.1f", ft_max);
   tiny_text(79, b, c_white);

   tiny_text(96, "MIN", c_blue);
   snprintf(b, sizeof(b), "%.1f", ft_min);
   tiny_text(103, b, c_white);

   tiny_text(120, "AVG", c_mag);
   snprintf(b, sizeof(b), "%.1f", ft_avg);
   tiny_text(127, b, c_white);

   tiny_text(144, "BAT", c_green);
   snprintf(b, sizeof(b), "%d%%", (int)vbat_percent);
   tiny_text(151, b, c_green);

   tiny_text(168, "V", c_cyan);
   snprintf(b, sizeof(b), "%.2fV", bat_v);
   tiny_text(175, b, c_cyan);

   tft.setRotation(1);
   tft.pushImage(INFO_X, 0, INFO_STRIP_W, INFO_STRIP_H, infoStrip);
}

// 在热图上方绘制 OSD 提示；返回当前是否处于显示期
bool draw_osd(){
   if (osd_text[0] != 0 && (long)(millis() - osd_until_ms) < 0) {
      tft.setRotation(1);
      tft.setTextSize(2);
      tft.setTextColor(osd_color, TFT_BLACK, true);
      int len = (int)strlen(osd_text);
      int ox = IMG_X + (VIEW_W - len * 12) / 2;
      if (ox < IMG_X + 2) ox = IMG_X + 2;
      tft.setCursor(ox, IMG_Y + 12);
      tft.printf("%s", osd_text);
      tft.setTextSize(1);
      tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
      return true;
   }
   osd_text[0] = 0;
   return false;
}

// ================= 温度增强管线（v6.2） =================
// 处理顺序（均在 32x32 原始温度场上完成，放大之前）：
//   原始 Q8 温度 -> 运动自适应时域滤波 -> 无快门 NUC -> 双边细节层增强
//   -> 1%/99% 分位 AGC 范围（EMA 时间平滑） -> 4x4 分块 CLAHE 映射表 -> 插值放大 -> 伪彩
// image_mode:
//   0 STANDARD   原始整帧极值线性映射（对比用，不做 CLAHE / 细节增强）
//   1 AUTO GAIN  时域降噪 + 细节层 x1.28 + 分块 CLAHE（默认）
//   2 SMOOTH     1/16 强时域积分 + 细节层 x1.28 + 分块 CLAHE，最小跨度 0.2°C
//   3 HDR        时域降噪 + 细节层 x1.59 + 分块 CLAHE（更强局部对比）
static int32_t tflt[32][32];
static bool    tflt_inited = false;
static int32_t twork[32][32];
static int32_t disp_lo = 0, disp_hi = 1; // 映射的低温端 / 高温端（Q8）
static bool    range_inited = false;     // 范围 EMA 是否已初始化
static uint8_t range_last_mode = 0xFF;   // 模式切换时重置范围平滑

// ================= 优化2：无快门固定图案噪声校正（场景自适应 NUC） =================
// 每个像素的固定偏置表现为静止的网格/斑块，时间滤波去不掉。
// 这里缓慢估计每个像素相对 8 邻域的长期平均偏差并扣除；
// 仅在画面静止、且局部 3x3 不是真实温度边缘时学习，避免把热源轮廓学掉。
static int32_t nuc_off[32][32];       // 估计的偏置（Q8，从温度场中减去）
static int32_t tprev[32][32];         // 上一帧（校正后）温度场，用于画面运动检测
static bool    nuc_prev_ok = false;

void nuc_reset(){
   memset(nuc_off, 0, sizeof(nuc_off));
   nuc_prev_ok = false;
}

static void nuc_update(){
   if (!flag_use_nuc) { nuc_prev_ok = false; return; }

   bool allow = false;
   if (nuc_prev_ok) {
      // 1) 画面运动检测：与上一帧（校正后）比较平均绝对差
      int64_t motion = 0;
      for (int i = 0; i < 32; i++)
         for (int j = 0; j < 32; j++) {
            int32_t d = tflt[i][j] - nuc_off[i][j] - tprev[i][j];
            motion += (d >= 0) ? d : -d;
         }
      motion /= 1024;
      int32_t th = (image_mode == 0) ? 400 : 200;   // 约 0.16°C / 0.08°C（Q8: 1°C = 2560）
      allow = (motion < th);
   }
   if (allow) {
      // 2) 只在局部平坦区（非真实边缘）估计偏置
      for (int i = 1; i < 31; i++) {
         for (int j = 1; j < 31; j++) {
            int32_t c = tflt[i][j] - nuc_off[i][j];
            int32_t mn = c, mx = c, sum = 0;
            for (int di = -1; di <= 1; di++) {
               for (int dj = -1; dj <= 1; dj++) {
                  if (di == 0 && dj == 0) continue;
                  int32_t q = tflt[i + di][j + dj] - nuc_off[i + di][j + dj];
                  if (q < mn) mn = q;
                  if (q > mx) mx = q;
                  sum += q;
               }
            }
            if (mx - mn > 1000) continue;              // 3x3 范围 >0.39°C：真实边缘，不学习
            int32_t err = c - (sum >> 3);
            int32_t no = nuc_off[i][j] + (err >> 7);   // 1/128 慢速积分，避免吃掉真实场景
            if (no > 512) no = 512;                    // 限幅 ±0.2°C
            if (no < -512) no = -512;
            nuc_off[i][j] = no;
         }
      }
   }
   // 3) 应用偏置并保存本帧（校正后）
   for (int i = 0; i < 32; i++) {
      for (int j = 0; j < 32; j++) {
         int32_t v = tflt[i][j] - nuc_off[i][j];
         tflt[i][j] = v;
         tprev[i][j] = v;
      }
   }
   nuc_prev_ok = true;
}

// ================= 双边细节层增强（v6.2，取代原 HDR 的 3x3 均值基底） =================
// 基底 = 3x3 保边（双边）滤波结果（温差 >=0.3°C 不跨边混合），
// 细节层 = 原图 - 基底，按模式增益放大后加回：只放大真实细节，不放大跨边噪声与插值伪影。
static int32_t tbila[32][32];

inline uint16_t detail_gain_q8(){
   switch (image_mode) {
      case 3: return 152;  // HDR: 细节层 x1.59
      case 1: return 72;   // AUTO GAIN: x1.28
      case 2: return 72;   // SMOOTH: x1.28
      default: return 0;   // STANDARD: 关闭
   }
}

static void bilateral_filter_field(){
   for (int i = 0; i < 30; i++) {
      for (int j = 0; j < 32; j++) {
         int32_t center = twork[i][j];
         int32_t sum = center * 8;
         int wsum = 8;
         for (int di = -1; di <= 1; di++) {
            int ii = i + di; if (ii < 0) ii = 0; if (ii > 29) ii = 29;
            for (int dj = -1; dj <= 1; dj++) {
               if (di == 0 && dj == 0) continue;
               int jj = j + dj; if (jj < 0) jj = 0; if (jj > 31) jj = 31;
               int32_t ad = twork[ii][jj] - center;
               if (ad < 0) ad = -ad;
               int rw = 256 - (int)(ad / 3); // 0.1°C 差 -> 170；>=0.3°C -> 0
               if (rw <= 0) continue;
               int sw = (di == 0 || dj == 0) ? 2 : 1;
               int w = sw * rw;
               sum += twork[ii][jj] * w;
               wsum += w;
            }
         }
         tbila[i][j] = sum / wsum;
      }
   }
   for (int i = 30; i < 32; i++)
      for (int j = 0; j < 32; j++) tbila[i][j] = twork[i][j];
}

static void detail_enhance_update(){
   uint16_t g8 = detail_gain_q8();
   if (g8 == 0) return;
   bilateral_filter_field();
   for (int i = 0; i < 30; i++) {
      for (int j = 0; j < 32; j++) {
         int32_t base = tbila[i][j];
         twork[i][j] = base + (((twork[i][j] - base) * (int32_t)(256 + g8)) >> 8);
      }
   }
}

// ================= 优化3：分块 CLAHE（4x4 tile，128 bin，表间双线性，v6.2） =================
// 32x32 温度场分成 4x4 个 tile（列 8px；行 8/8/7/7 共 30 行），每块独立建直方图 ->
// 对比度限制 -> CDF 映射；取值时在相邻 4 个 tile 的映射结果之间双线性混合消除块边界；
// 每块映射表每帧向目标平滑 1/8，避免亮度/对比度呼吸。
#define CL_TILES 4
#define CL_BINS  128
static const uint8_t cl_row_b[CL_TILES + 1] = {0, 8, 16, 23, 30};
static const uint8_t cl_col_b[CL_TILES + 1] = {0, 8, 16, 24, 32};
static const uint8_t cl_row_c[CL_TILES] = {28, 92, 152, 212}; // tile 中心（行，Q3 定点）
static const uint8_t cl_col_c[CL_TILES] = {28, 92, 156, 220}; // tile 中心（列，Q3 定点）
static uint8_t  cl_r0[30], cl_r1[30], cl_rf[30];
static uint8_t  cl_c0[32], cl_c1[32], cl_cf[32];
static uint16_t cl_lut[CL_TILES * CL_TILES][CL_BINS];
static uint16_t cl_tgt[CL_BINS];
static bool     cl_lut_inited = false;
static bool     cl_axes_ready = false;
static uint8_t  he_weight = 0;     // 0..4：CLAHE 混合强度，由实际温差自动决定

static void clahe_axis(uint8_t pos, const uint8_t cen[CL_TILES], uint8_t* k0, uint8_t* k1, uint8_t* fr){
   if (pos <= cen[0]) { *k0 = 0; *k1 = 0; *fr = 0; return; }
   if (pos >= cen[CL_TILES - 1]) { *k0 = CL_TILES - 1; *k1 = CL_TILES - 1; *fr = 0; return; }
   for (int k = 0; k < CL_TILES - 1; k++) {
      if (pos <= cen[k + 1]) {
         *k0 = (uint8_t)k; *k1 = (uint8_t)(k + 1);
         *fr = (uint8_t)(((int)(pos - cen[k]) * 256) / (int)(cen[k + 1] - cen[k]));
         return;
      }
   }
}

static void clahe_axes_init(){
   if (cl_axes_ready) return;
   for (int i = 0; i < 30; i++) clahe_axis((uint8_t)(i * 8 + 4), cl_row_c, &cl_r0[i], &cl_r1[i], &cl_rf[i]);
   for (int j = 0; j < 32; j++) clahe_axis((uint8_t)(j * 8 + 4), cl_col_c, &cl_c0[j], &cl_c1[j], &cl_cf[j]);
   cl_axes_ready = true;
}

static void clahe_build(const int32_t field[32][32], int32_t span){
   clahe_axes_init();
   const int w_he = ((int)he_weight * 3) / 4;  // 0..3：与线性映射按 w_he : (4-w_he) 混合
   for (int tr = 0; tr < CL_TILES; tr++) {
      for (int tc = 0; tc < CL_TILES; tc++) {
         const int r0 = cl_row_b[tr], r1 = cl_row_b[tr + 1];
         const int c0 = cl_col_b[tc], c1 = cl_col_b[tc + 1];
         const int total = (r1 - r0) * (c1 - c0);
         memset(cl_tgt, 0, sizeof(cl_tgt));
         for (int i = r0; i < r1; i++) {
            for (int j = c0; j < c1; j++) {
               int32_t d = field[i][j] - disp_lo;
               if (d < 0) d = 0;
               if (d > span) d = span;
               int b = (int)(((int64_t)d * (CL_BINS - 1)) / span);
               cl_tgt[b]++;
            }
         }
         // 对比度限制：单 bin 最多 total/8 个像素（约 8/64），超出部分均匀回填
         uint16_t clip = (uint16_t)(total / 8);
         if (clip < 2) clip = 2;
         int excess = 0;
         for (int b = 0; b < CL_BINS; b++) {
            if (cl_tgt[b] > clip) { excess += (int)cl_tgt[b] - (int)clip; cl_tgt[b] = clip; }
         }
         if (excess > 0) {
            uint16_t q = (uint16_t)(excess / CL_BINS);
            uint16_t rr = (uint16_t)(excess % CL_BINS);
            for (int b = 0; b < CL_BINS; b++) cl_tgt[b] = (uint16_t)(cl_tgt[b] + q + (b < rr ? 1 : 0));
         }
         // CDF -> 0..4095，与线性映射混合
         int acc = 0;
         for (int b = 0; b < CL_BINS; b++) {
            acc += cl_tgt[b];
            int cl_v  = (int)(((int64_t)acc * 4095) / total);
            int lin_v = (int)(((int64_t)b * 4095) / (CL_BINS - 1));
            cl_tgt[b] = (uint16_t)((cl_v * w_he + lin_v * (4 - w_he)) / 4);
         }
         // 每个 tile 映射表向目标平滑 1/8
         uint16_t *lut = cl_lut[tr * CL_TILES + tc];
         if (!cl_lut_inited) {
            memcpy(lut, cl_tgt, sizeof(cl_tgt));
         } else {
            for (int b = 0; b < CL_BINS; b++) {
               int diff = (int)cl_tgt[b] - (int)lut[b];
               lut[b] = (uint16_t)((int)lut[b] + (diff >> 3));
            }
         }
      }
   }
   cl_lut_inited = true;
}

static inline int clahe_eval(const uint16_t* lut, int bin, int frac){
   if (bin >= CL_BINS - 1) return lut[CL_BINS - 1];
   int a = lut[bin], b = lut[bin + 1];
   return a + (((b - a) * frac) >> 8);
}

static void filter_update(){
   uint8_t sh;
   if (image_mode == 0)      sh = 0;  // 标准模式不滤波
   else if (image_mode == 2) sh = 4;  // 1/16 强时域积分
   else                      sh = 2;  // 1/4 时域低通（AUTO / HDR）

   for (int i = 0; i < 32; i++) {
      for (int j = 0; j < 32; j++) {
         int32_t raw = data_q8[i][j];   // Q8 温度，保留 0.1°C 以下小数
         if (image_mode == 0) { tflt[i][j] = raw; continue; }
         if (!tflt_inited) { tflt[i][j] = raw; continue; }
         int32_t diff = raw - tflt[i][j];
         // 运动自适应：静止小波动强降噪，真实温度突变快速跟随，减少移动目标拖影
         uint8_t psh = sh;
         int32_t ad = (diff >= 0) ? diff : -diff;
         if (ad > (20 * 256)) psh = 0;       // >2.0°C：立即跟随
         else if (ad > (8 * 256) && psh > 1) psh = 1; // >0.8°C：1/2 更新
         if (psh == 0) tflt[i][j] = raw;
         else tflt[i][j] += (diff >= 0) ? (diff >> psh) : -((-diff + (1 << psh) - 1) >> psh);
      }
   }
   tflt_inited = true;

   nuc_update();              // 无快门固定图案噪声校正（原地作用于 tflt）
   memcpy(twork, tflt, sizeof(twork));
   detail_enhance_update();   // 双边细节层增强（STANDARD 关闭）
}

// 计算显示映射的上下端：稳健分位拉伸 + 最小跨度 + EMA 时间平滑
static void compute_range(){
   if (image_mode != range_last_mode) { range_last_mode = image_mode; range_inited = false; }
   if (image_mode == 0) {
      disp_lo = (int32_t)T_min << 8;
      disp_hi = (int32_t)T_max << 8;
      if (disp_hi <= disp_lo) disp_hi = disp_lo + 256;
      range_inited = false;
      return;
   }
   // 与驱动 T_max/T_min 统计区域一致：m,n = 3..29（27x27 = 729 个像素）
   int32_t mn = twork[3][3], mx = mn;
   for (int i = 3; i <= 29; i++) {
      for (int j = 3; j <= 29; j++) {
         int32_t v = twork[i][j];
         if (v < mn) mn = v;
         if (v > mx) mx = v;
      }
   }
   int32_t lo = mn, hi = mx;
   if (mx - mn > 32) { // 跨度大于约 0.3°C 时做 1%/99% 分位裁剪
      enum { NB = 128 };
      static uint16_t hist[NB];
      memset(hist, 0, sizeof(hist));
      int32_t span = mx - mn;
      for (int i = 3; i <= 29; i++) {
         for (int j = 3; j <= 29; j++) {
            int b = (int)(((twork[i][j] - mn) * (NB - 1)) / span);
            if (b < 0) b = 0; if (b > NB - 1) b = NB - 1;
            hist[b]++;
         }
      }
      const int total = 27 * 27;
      int trim = total / 100; if (trim < 1) trim = 1;
      int acc = 0, bl = 0, bh = NB - 1;
      for (int b = 0; b < NB; b++) { acc += hist[b]; if (acc >= trim) { bl = b; break; } }
      acc = 0;
      for (int b = NB - 1; b >= 0; b--) { acc += hist[b]; if (acc >= trim) { bh = b; break; } }
      lo = mn + (int32_t)(((int64_t)bl * span) / (NB - 1));
      hi = mn + (int32_t)(((int64_t)bh * span) / (NB - 1));
   }
   // 最小显示跨度：AUTO/HDR 0.4°C，SMOOTH 0.2°C，防止纯噪声被放大成满屏花纹
   int32_t minspan = (image_mode == 2) ? (2 * 256) : (4 * 256);
   int32_t rawspan = hi - lo;            // 实际温度跨度（用于决定 CLAHE 强度）
   if (hi - lo < minspan) {
      int32_t c = (lo + hi) / 2;
      lo = c - minspan / 2;
      hi = lo + minspan;
   }
   // v6.2: 范围 EMA 时间平滑（每帧 1/4 或 1/8），避免逐帧跳变造成亮度呼吸/闪烁
   if (!range_inited) {
      disp_lo = lo; disp_hi = hi; range_inited = true;
   } else {
      int rsh = (image_mode == 2) ? 3 : 2;
      disp_lo += (lo - disp_lo) >> rsh;
      disp_hi += (hi - disp_hi) >> rsh;
      if (disp_hi - disp_lo < 64) disp_hi = disp_lo + 64;
   }
   // CLAHE 强度 0..4：实际跨度 <= minspan 时不用（纯线性，避免放大噪声），
   // 达到 2*minspan 时全强度，中间线性过渡
   int w4 = (int)(((int64_t)(rawspan - minspan) * 4) / minspan);
   if (w4 < 0) w4 = 0;
   if (w4 > 4) w4 = 4;
   he_weight = (uint8_t)w4;
}

// 温度 -> 12bit 归一化显示场。
// v6.2: 非 STANDARD 模式走 4x4 分块 CLAHE 映射（tile 间双线性混合），STANDARD 保持线性。
static void prepare_display_pixels(){
   int32_t span = disp_hi - disp_lo;
   if (span < 1) span = 1;
   if (image_mode != 0) {
      clahe_build(twork, span);
      for (int i = 0; i < 32; i++) {
         int ii = (i < 30) ? i : 29;
         int r0 = cl_r0[ii], r1 = cl_r1[ii], rf = cl_rf[ii];
         for (int j = 0; j < 32; j++) {
            int32_t d = twork[i][j] - disp_lo;
            if (d < 0) d = 0;
            if (d > span) d = span;
            int pos8 = (int)(((int64_t)d * ((CL_BINS - 1) * 256)) / span);
            int bin = pos8 >> 8;
            int frac = pos8 & 255;
            if (bin >= CL_BINS - 1) { bin = CL_BINS - 1; frac = 0; }
            int c0 = cl_c0[j], c1 = cl_c1[j], cf = cl_cf[j];
            int v00 = clahe_eval(cl_lut[r0 * CL_TILES + c0], bin, frac);
            int v01 = clahe_eval(cl_lut[r0 * CL_TILES + c1], bin, frac);
            int v10 = clahe_eval(cl_lut[r1 * CL_TILES + c0], bin, frac);
            int v11 = clahe_eval(cl_lut[r1 * CL_TILES + c1], bin, frac);
            int vt = v00 + (((v01 - v00) * cf) >> 8);
            int vb = v10 + (((v11 - v10) * cf) >> 8);
            int out = vt + (((vb - vt) * rf) >> 8);
            if (out < 0) out = 0;
            if (out > 4095) out = 4095;
            map_pixel[i][j] = (uint16_t)out;
         }
      }
      return;
   }
   for (int i = 0; i < 32; i++) {
      for (int j = 0; j < 32; j++) {
         int32_t d = twork[i][j] - disp_lo;
         int mapped;
         if (d <= 0) mapped = 0;
         else if (d >= span) mapped = 4095;
         else mapped = (int)(((int64_t)d * 4095) / span);
         map_pixel[i][j] = (uint16_t)mapped;
      }
   }
}

// 计算光标位置与温度：
//   cursor_mode 0 = 固定选点（跟随触摸）
//   cursor_mode 1 = 自动追踪最高温像素
//   cursor_mode 2 = 隐藏
void update_cursor(){
   if (cursor_mode == 1) {
      // 在增强后的温度场上找最高温，避免原始噪声让十字来回跳
      int xi = 3, xj = 3;
      int32_t best = twork[3][3];
      int r0 = (image_mode == 0) ? 0 : 3;
      int r1 = (image_mode == 0) ? 29 : 29;
      int c0 = (image_mode == 0) ? 0 : 3;
      int c1 = (image_mode == 0) ? 31 : 29;
      for (int i = r0; i <= r1; i++) {
         for (int j = c0; j <= c1; j++) {
            if (twork[i][j] > best) { best = twork[i][j]; xi = i; xj = j; }
         }
      }
      float fy = ((float)xi + 0.5f) * (float)VIEW_H / 30.0f - 0.5f;
      int tr = (int)(fy + 0.5f);
      if (tr < 0) tr = 0; if (tr > VIEW_H - 1) tr = VIEW_H - 1;
      int dy = VIEW_H - 1 - tr;
      float fx = ((float)xj + 0.5f) * (float)VIEW_W / 32.0f - 0.5f;
      int dx = (int)(fx + 0.5f);
      if (dx < 0) dx = 0; if (dx > VIEW_W - 1) dx = VIEW_W - 1;
      cursor_x = IMG_X + dx;
      cursor_y = IMG_Y + dy;
      ft_point = (float)best / 2560.0f - 273.15f;
   } else {
      cursor_x = (int)test_point[0];
      cursor_y = (int)test_point[1];
      int lx = cursor_x - IMG_X;
      int ly = cursor_y - IMG_Y;
      if (lx < 0) lx = 0; if (lx > VIEW_W - 1) lx = VIEW_W - 1;
      if (ly < 0) ly = 0; if (ly > VIEW_H - 1) ly = VIEW_H - 1;
      int tr = VIEW_H - 1 - ly;
      int iy = (tr * 30) / VIEW_H;
      int ix = (lx * 32) / VIEW_W;
      if (iy < 0) iy = 0; if (iy > 29) iy = 29;
      if (ix < 0) ix = 0; if (ix > 31) ix = 31;
      if (image_mode == 0) ft_point = (float)data_q8[iy][ix] / 2560.0f - 273.15f;
      else                 ft_point = (float)twork[iy][ix] / 2560.0f - 273.15f;
   }
}

// 用来处理画面被暂停时的热成像图层的渲染工作
void freeze_handeler(){
   static bool osd_was_active = false;
   if (flag_clear_cursor) {
      prepare_display_pixels(); // 暂停中切换算法也基于同一帧温度重新生成显示场
      draw();
      flag_clear_cursor=false;
   }
   tft.setRotation(1);
   tft.setTextSize(2);
   tft.setTextColor(TFT_YELLOW, TFT_BLACK, true);
   tft.setCursor(70, 18);
   tft.printf("PAUSE");
   tft.setTextSize(1);
   tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
   if (cursor_mode != 2) {
      show_local_temp(display_temp(ft_point), cursor_x, cursor_y);
   }
   bool osd_active = draw_osd();
   if (osd_was_active && !osd_active) {
      flag_clear_cursor = true; // OSD 结束后重绘整帧来清除提示字
   }
   osd_was_active = osd_active;
}

// 探头准备期间的渲染管线
void preparing_loop(){
   tft.setRotation(1);
   if (prob_status == PROB_CONNECTING){
      tft.setCursor(20, 200);
      tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
      tft.setTextSize(1);
      tft.fillRect(20, 200, 240, 30, TFT_BLACK); 
      tft.printf("Triying to connect to HTPAd");
      tft.setCursor(20, 210);
      tft.printf("address: %d\n", SENSOR_ADDRESS);
      delay(10);
   }else if(prob_status == PROB_INITIALIZING){
      tft.setCursor(20, 200);
      tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
      tft.setTextSize(1);
      tft.fillRect(20, 200, 240, 30, TFT_BLACK); 
      tft.printf("HTPAd is ready, initializing...\n");
      delay(10);
   }else if(prob_status == PROB_PREPARING){
      tft.setCursor(20, 200);
      tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
      tft.setTextSize(1);
      tft.fillRect(20, 200, 240, 30, TFT_BLACK); 
      tft.printf("HTPAd initializing... \n"); 
      delay(10);
   }
}

// 探头准备期间的渲染管线
void refresh_status(){
   tft.setCursor(20, 200);
   tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
   tft.setTextSize(1);
   tft.fillRect(20, 200, 240, 30, TFT_BLACK); 
   tft.printf("prepering touch panel...");
   delay(10);
}

// 主渲染循环
void screen_loop(){
   if(!flag_in_photo_mode){
      diag_stage = 20;
      unsigned long lock_t0 = millis();
      while (prob_lock == true) {
         delay(2);
         if (millis() - lock_t0 > 300) { return; } // 传感器占用锁超时：跳过本帧，避免死等
      }
      pix_cp_lock = true;

      diag_stage = 21;
      filter_update();
      compute_range();

      prepare_display_pixels();

      update_cursor();

      float ft_max, ft_min, ft_avg;
      if (image_mode == 0) {
         ft_max = display_temp((float)T_max / 10.0f - 273.15f);
         ft_min = display_temp((float)T_min / 10.0f - 273.15f);
         ft_avg = display_temp((float)T_avg / 10.0f - 273.15f);
      } else {
         // 右侧读数用增强后的温度场，和屏幕显示一致且不跳动
         int32_t mx = twork[3][3], mn = twork[3][3];
         int32_t sum = 0;
         for (int i = 3; i <= 29; i++) {
            for (int j = 3; j <= 29; j++) {
               int32_t v = twork[i][j];
               if (v > mx) mx = v;
               if (v < mn) mn = v;
               sum += v;
            }
         }
         ft_max = display_temp((float)mx / 2560.0f - 273.15f);
         ft_min = display_temp((float)mn / 2560.0f - 273.15f);
         ft_avg = display_temp((float)(sum / 729) / 2560.0f - 273.15f);
      }
      pix_cp_lock = false;

      unsigned long cm_t0 = millis();
      while (cmap_loading_lock == true) { delay(1); if (millis() - cm_t0 > 300) break; }
      draw();
      diag_stage = 25;
      draw_info_bar(ft_max, ft_min, ft_avg);
      diag_stage = 26;
      if (cursor_mode != 2) {
         show_local_temp(display_temp(ft_point), cursor_x, cursor_y);
      }
      diag_stage = 27;
      draw_osd();
      diag_stage = 28;
   }else{
      diag_stage = 29;
      freeze_handeler();
      diag_stage = 28;
   }
}

#endif
