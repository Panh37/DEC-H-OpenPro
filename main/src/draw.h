#ifndef DWAR_H
#define DWAR_H

// ============================================================================
// draw.h — v6.3 显示与事件驱动渲染（核心1）
//   * 只使用完整测量帧 ThermalFrame 的 q8 / 统计字段做温度读数（测温与视觉分离）
//   * 视觉场由 thermal_algo.h 计算（Q12 亮度 -> 可分离插值 -> 伪彩）
//   * 只有真实新帧或 UI 变化/过期状态切换才重绘（事件驱动）
//   * 右侧信息栏 20x108 缓冲（Y=72..179），节省 5280 字节 SRAM
// ============================================================================
#include <Arduino.h>
#include "device/screen.h"
#include "shared_val.h"
#include "comm_bus.h"
#include "thermal_algo.h"
#include "colormap.h"
#include "device/bat.h"

#define IMG_X UI_IMG_X
#define IMG_Y UI_IMG_Y
#define INFO_X UI_INFO_X

// 温度单位转换（摄氏度 -> 显示单位）
inline float display_temp(float celsius){
   return flag_fahrenheit ? (celsius * 9.0f / 5.0f + 32.0f) : celsius;
}

// 整帧 16bit 显存（240x240 RGB565，4 字节对齐）——唯一一份，不额外复制
static uint16_t fb16[VIEW_W * VIEW_H] __attribute__((aligned(4)));
// 右侧信息栏小画布：只覆盖实际绘制范围 Y=72..179（20x108）
static uint16_t infoStrip[INFO_STRIP_W * INFO_STRIP_H];

// ---------------------------------------------------------------------------
// 显示状态（核心1）
// ---------------------------------------------------------------------------
static ThermalFrame* viewFrame = nullptr;   // 当前显示/暂停保留的完整测量帧
static uint32_t lastIngestedSeq = 0;         // 最近一次进入视觉链的测量帧序号
static uint32_t shownSeq = 0;
static uint32_t shownMs = 0;
static uint32_t draws_count = 0;
static uint32_t lastRenderUs = 0;
static bool     pausedFrameWasFresh = false;
static bool     wasPaused = false;
static bool     lastStale = true;
static bool     osdWasActive = false;
static bool     infoInited = false;

// 光标几何与温度
int cursor_x = UI_IMG_X + UI_IMG_W / 2;
int cursor_y = UI_IMG_Y + UI_IMG_H / 2;
static int cursorSrcRow = 16, cursorSrcCol = 16;

// 右侧读数缓存（避免 INFO-only 刷新时重算）
struct DrawReadouts {
   bool stat_ok;
   float tmax, tmin, tavg;    // 已转换显示单位
   bool point_ok;
   float tpoint;              // 已转换显示单位
   bool age_ok;
};
static DrawReadouts g_last_ro;

// ---------------------------------------------------------------------------
// 右侧 20px 极窄信息栏（3x5 点阵小字体，局部坐标 0..107）
// ---------------------------------------------------------------------------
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

static void tiny_text(int yLocal, const char* s, uint16_t col){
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
               int py = yLocal + r;
               if (px >= 0 && px < INFO_STRIP_W && py >= 0 && py < INFO_STRIP_H) {
                  infoStrip[py * INFO_STRIP_W + px] = col;
               }
            }
         }
      }
   }
}

// 20px 宽（5 字符 x 4px）内的温度格式化：正负号/大小数自动减少小数位避免截断
static void fmt_temp_short(char* out, size_t outsz, bool ok, float val){
   if (!ok) { strncpy(out, "--", outsz); out[outsz - 1] = 0; return; }
   char tmp[20];
   snprintf(tmp, sizeof(tmp), "%.1f", val);
   if ((int)strlen(tmp) > 5) snprintf(tmp, sizeof(tmp), "%.0f", val);
   if ((int)strlen(tmp) > 5) snprintf(tmp, sizeof(tmp), "%.0f", (val > 0 ? val + 0.5f : val - 0.5f));
   strncpy(out, tmp, outsz);
   out[outsz - 1] = 0;
}

void draw_info_bar(bool stat_ok, float tmax_disp, float tmin_disp, float tavg_disp);

void draw_info_bar(bool stat_ok, float tmax_disp, float tmin_disp, float tavg_disp){
   const uint16_t c_white = tft.color565(230, 238, 255);
   const uint16_t c_red   = tft.color565(255, 80, 80);
   const uint16_t c_blue  = tft.color565(90, 140, 255);
   const uint16_t c_mag   = tft.color565(230, 90, 255);
   const uint16_t c_green = tft.color565(60, 235, 140);
   const uint16_t c_cyan  = tft.color565(0, 220, 255);

   memset(infoStrip, 0, sizeof(infoStrip));
   char b[16];

   tiny_text(0, "MAX", c_red);
   fmt_temp_short(b, sizeof(b), stat_ok, tmax_disp);
   tiny_text(7, b, c_white);

   tiny_text(24, "MIN", c_blue);
   fmt_temp_short(b, sizeof(b), stat_ok, tmin_disp);
   tiny_text(31, b, c_white);

   tiny_text(48, "AVG", c_mag);
   fmt_temp_short(b, sizeof(b), stat_ok, tavg_disp);
   tiny_text(55, b, c_white);

   tiny_text(72, "BAT", c_green);
   snprintf(b, sizeof(b), "%d%%", (int)vbat_percent);
   tiny_text(79, b, c_green);

   char vb[16];
   snprintf(vb, sizeof(vb), "%.2fV", bat_v);
   tiny_text(96, "V", c_cyan);
   // 电压单独使用 5 字符以内格式（"4.16V" 正好 5 字符）
   tiny_text(103, vb, c_cyan);

   tft.pushImage(INFO_X, INFO_STRIP_Y, INFO_STRIP_W, INFO_STRIP_H, infoStrip);
}

// 热图上方 OSD 提示
bool draw_osd(){
   if (osd_text[0] != 0 && (long)(millis() - osd_until_ms) < 0) {
      tft.setTextSize(2);
      tft.setTextColor(osd_color, TFT_BLACK, true);
      int len = (int)strlen(osd_text);
      int ox = IMG_X + (VIEW_W - len * 12) / 2;
      if (ox < IMG_X + 2) ox = IMG_X + 2;
      if (ox + len * 12 > IMG_X + VIEW_W - 2) ox = IMG_X + VIEW_W - 2 - len * 12;
      tft.setCursor(ox, IMG_Y + 12);
      tft.printf("%s", osd_text);
      tft.setTextSize(1);
      tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
      return true;
   }
   osd_text[0] = 0;
   return false;
}

// 居中提示文字（实心背景，覆盖热图局部）
static void draw_centered_hint(const char* txt, int y, uint16_t color, int size){
   tft.setTextSize(size);
   tft.setTextColor(color, TFT_BLACK, true);
   int len = (int)strlen(txt);
   int w = len * 6 * size;
   int x = IMG_X + (VIEW_W - w) / 2;
   if (x < IMG_X + 1) x = IMG_X + 1;
   tft.setCursor(x, y);
   tft.printf("%s", txt);
   tft.setTextSize(1);
   tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
}

// ---------------------------------------------------------------------------
// 从完整测量帧计算温度读数（唯一数据源 = ThermalFrame）
// ---------------------------------------------------------------------------
static void compute_readouts(uint32_t now, bool stale, DrawReadouts* ro){
   ro->stat_ok = false; ro->point_ok = false;
   ro->tmax = ro->tmin = ro->tavg = 0.0f; ro->tpoint = 0.0f;
   ro->age_ok = false;
   const ThermalFrame* f = viewFrame;
   if (!f || f->seq == 0) return;

   bool ageOk = flag_in_photo_mode ? pausedFrameWasFresh : frame_age_valid(now, f->ms, 1500);
   if (stale) ageOk = false;
   ro->age_ok = ageOk;

   // 右侧 MAX/MIN/AVG：只来自真实测量帧 ROI 统计，且需标定可信 + 未过期
   if (ageOk && frame_stats_valid(f)) {
      ro->stat_ok = true;
      ro->tmax = display_temp(celsius_from_q8(f->high));
      ro->tmin = display_temp(celsius_from_q8(f->low));
      ro->tavg = display_temp(celsius_from_q8(f->mean));
   }

   // 光标位置与点温
   if (cursor_mode == 1) {
      // 自动追踪最高温：位置与温度都来自真实测量帧统计区
      int sc = f->peakCol, sr = f->peakRow;
      if (sc < 0) sc = 0; if (sc > 31) sc = 31;
      if (sr < 0) sr = 0; if (sr > 31) sr = 31;
      cursorSrcCol = sc; cursorSrcRow = sr;
      int dx = algo_src_to_out(sc);
      int tr = algo_src_to_out(sr);
      cursor_x = IMG_X + dx;
      cursor_y = IMG_Y + (VIEW_H - 1 - tr);
      bool ok = ageOk && f->calibrated && f->roiClipped == 0;
      ro->point_ok = ok;
      if (ok) ro->tpoint = display_temp(celsius_from_q8(f->high));
   } else if (cursor_mode == 0) {
      int tx = (int)test_point[0], ty = (int)test_point[1];
      if (tx < IMG_X) tx = IMG_X; if (tx > IMG_X + VIEW_W - 1) tx = IMG_X + VIEW_W - 1;
      if (ty < IMG_Y) ty = IMG_Y; if (ty > IMG_Y + VIEW_H - 1) ty = IMG_Y + VIEW_H - 1;
      cursor_x = tx; cursor_y = ty;
      int sx, sy;
      algo_screen_to_source(tx, ty, IMG_X, IMG_Y, &sx, &sy);
      cursorSrcCol = sx; cursorSrcRow = sy;
      // 固定光标：只有该像元自身不可信/未标定/过期才隐藏；其他位置超范围不影响
      bool ok = ageOk && f->calibrated && frame_pixel_valid(f, sy, sx);
      ro->point_ok = ok;
      if (ok) ro->tpoint = display_temp(celsius_from_q8(f->q8[sy][sx]));
   } else {
      ro->point_ok = false; // 隐藏光标
   }
}

// 十字光标 + 温度标签：限制在 240x240 图像边界内，不覆盖右侧信息栏
static void draw_cursor_overlay(bool show, bool ok, float tpoint_disp){
   if (!show) return;
   int x = cursor_x, y = cursor_y;
   int ix0 = IMG_X, ix1 = IMG_X + VIEW_W - 1;
   int iy0 = IMG_Y, iy1 = IMG_Y + VIEW_H - 1;
   if (x < ix0) x = ix0; if (x > ix1) x = ix1;
   if (y < iy0) y = iy0; if (y > iy1) y = iy1;
   // 十字（白外黑内）
   int hx0 = x - 4; if (hx0 < ix0) hx0 = ix0;
   int hx1 = x + 4; if (hx1 > ix1) hx1 = ix1;
   int vy0 = y - 4; if (vy0 < iy0) vy0 = iy0;
   int vy1 = y + 4; if (vy1 > iy1) vy1 = iy1;
   tft.drawFastHLine(hx0, y, hx1 - hx0 + 1, TFT_WHITE);
   tft.drawFastVLine(x, vy0, vy1 - vy0 + 1, TFT_WHITE);
   tft.drawFastHLine(x - 2 < ix0 ? ix0 : x - 2, y, (x + 2 > ix1 ? ix1 : x + 2) - (x - 2 < ix0 ? ix0 : x - 2) + 1, TFT_BLACK);
   tft.drawFastVLine(x, y - 2 < iy0 ? iy0 : y - 2, (y + 2 > iy1 ? iy1 : y + 2) - (y - 2 < iy0 ? iy0 : y - 2) + 1, TFT_BLACK);

   // 温度标签：按实际字符串宽度决定向左/向右，限制在热图内
   char lab[16];
   if (ok) snprintf(lab, sizeof(lab), "%.2f", tpoint_disp);
   else    snprintf(lab, sizeof(lab), "--");
   int tw = (int)strlen(lab) * 12; // 字号2：每字符 12px
   int lx;
   if (x + 10 + tw <= ix1 - 1) lx = x + 10;
   else lx = x - 10 - tw;
   if (lx < ix0 + 1) lx = ix0 + 1;
   if (lx + tw > ix1) lx = ix1 - tw;
   if (lx < ix0 + 1) lx = ix0 + 1;
   int ly = (y < iy0 + (VIEW_H / 2)) ? (y + 10) : (y - 22);
   if (ly < iy0 + 1) ly = iy0 + 1;
   if (ly + 16 > iy1) ly = iy1 - 16;
   tft.setTextSize(2);
   tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
   tft.setCursor(lx, ly);
   tft.printf("%s", lab);
   tft.setTextSize(1);
   tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
}

// 从 Q12 场重新插值并整帧 DMA 推到屏幕（唯一 240x240 显存，无额外复制）
static void render_image_dma(){
   diag_stage = 23;
   uint32_t t0 = micros();
   algo_resample_into(g_q12, interp_mode, colormap, fb16);
   tft.startWrite();
   tft.pushImageDMA(IMG_X, IMG_Y, VIEW_W, VIEW_H, fb16, fb16);
   tft.endWrite();
   draws_count++;
   lastRenderUs = (uint32_t)(micros() - t0);
   diag_stage = 24;
}

// 画提示层：PAUSE / SENSOR STALE / 标定提示（IMAGE ONLY / OUT OF RANGE）
static void draw_hints(bool stale, bool tempOk){
   if (flag_in_photo_mode) draw_centered_hint("PAUSE", IMG_Y + 6, TFT_YELLOW, 2);
   if (stale) {
      draw_centered_hint("SENSOR STALE", IMG_Y + (flag_in_photo_mode ? 30 : 6), TFT_RED, 2);
   } else if (viewFrame && viewFrame->seq != 0 && !viewFrame->calibrated) {
      const char* msg = (viewFrame->calReason & 2) ? "OUT OF RANGE" : "IMAGE ONLY";
      draw_centered_hint(msg, IMG_Y + VIEW_H - 18, 0xFFE0, 2);
   }
   // 真正超量程/不可信像元：画面用可信邻域仅显示修复，但保留明确的饱和/无效提示
   if (!stale && viewFrame && viewFrame->seq != 0 && viewFrame->calibrated && viewFrame->clipped > 0) {
      char cb[20];
      snprintf(cb, sizeof(cb), "CLIP %u", (unsigned)viewFrame->clipped);
      tft.setTextSize(1);
      tft.setTextColor(0xFD20, TFT_BLACK, true);
      tft.setCursor(IMG_X + 2, IMG_Y + VIEW_H - 9);
      tft.printf("%s", cb);
      tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
   }
   (void)tempOk;
}

// 首帧前的空界面（只画一次）
static void draw_empty_screen(){
   tft.fillScreen(TFT_BLACK);
   draw_info_bar(false, 0, 0, 0);
}

// ---------------------------------------------------------------------------
// 发布 UI 状态快照（核心1每轮 loop1 调用）
// ---------------------------------------------------------------------------
void publish_ui_status(){
   UiStatus s;
   s.magic = 0x44454348u; // 'DECH'
   s.bat_v = bat_v;
   s.bat_pct = vbat_percent;
   s.brightness = (uint8_t)brightness;
   s.interp_mode = interp_mode;
   s.cmap = cmap_now_choose;
   s.image_mode = image_mode;
   s.fahrenheit = flag_fahrenheit ? 1 : 0;
   s.nuc_on = flag_use_nuc ? 1 : 0;
   s.clahe_on = (image_mode == ALGO_MODE_STANDARD) ? 0 : 1;
   s.paused = flag_in_photo_mode ? 1 : 0;
   s.cursor_mode = cursor_mode;
   s.touch_ok = diag_touch_ok ? 1 : 0;
   s.streaming = flag_streaming ? 1 : 0;
   s.pad[0] = 0; s.pad[1] = 0;
   s.shown_seq = shownSeq;
   s.shown_ms = shownMs;
   s.draws = draws_count;
   s.render_us = lastRenderUs;
   s.noiseQ8 = g_noiseQ8;
   ui_status_publish(s);
}

// ---------------------------------------------------------------------------
// 事件驱动主渲染循环（核心1）
// ---------------------------------------------------------------------------
void screen_loop(){
   uint32_t now = millis();
   bool newFrame = false;

   // 1) 仅在非暂停状态下取走最新测量帧（暂停时保留 view，核心0仍持续发布）
   if (!flag_in_photo_mode) {
      ThermalFrame* v = nullptr;
      if (frame_bus_take(&v)) {
         if (v && v->seq != 0) { viewFrame = v; newFrame = true; }
      }
   }
   bool hasFrame = (viewFrame != nullptr) && (viewFrame->seq != 0);

   // 2) 暂停进入瞬间记录数据是否新鲜（暂停前已过期则不能因暂停而变成有效）
   if (flag_in_photo_mode && !wasPaused) {
      pausedFrameWasFresh = hasFrame && frame_age_valid(now, viewFrame->ms, 1500);
   }
   wasPaused = flag_in_photo_mode;

   // 3) 过期状态
   bool stale = true;
   if (hasFrame) {
      stale = flag_in_photo_mode ? !pausedFrameWasFresh : !frame_age_valid(now, viewFrame->ms, 1500);
   }
   if (stale != lastStale) { ui_redraw_bits |= UI_REDRAW_FULL; lastStale = stale; }

   // 4) OSD 到期：重绘以清除提示
   bool osdActive = (osd_text[0] != 0) && ((long)(now - osd_until_ms) < 0);
   if (osdWasActive && !osdActive) ui_redraw_bits |= UI_REDRAW_RENDER;
   osdWasActive = osdActive;

   uint8_t bits = ui_redraw_bits;

   // 5) 电池变化只刷新信息栏
   static uint8_t lastBatPct = 255;
   static int lastBatV100 = -1;
   int batV100 = (int)(bat_v * 100.0f + (bat_v >= 0 ? 0.5f : -0.5f));
   if ((int)vbat_percent != (int)lastBatPct || batV100 != lastBatV100) {
      lastBatPct = vbat_percent; lastBatV100 = batV100;
      ui_redraw_bits |= UI_REDRAW_INFO;
      bits |= UI_REDRAW_INFO;
   }

   bool doIngest = false, doVisual = false, doRender = false, needDraw = false, doInfoOnly = false;

   if (newFrame && !flag_in_photo_mode) { doIngest = true; needDraw = true; }
   if (bits & UI_REDRAW_FULL) { needDraw = true; if (hasFrame && !doIngest) doRender = true; }
   if (bits & UI_REDRAW_VISUAL) { needDraw = true; doVisual = true; }
   if (bits & UI_REDRAW_RENDER) { needDraw = true; doRender = true; }
   if (bits & UI_REDRAW_INFO) { doInfoOnly = true; }

   // 6) 只在真实新帧上推进视觉链/时域历史（每个序号只处理一次）
   if (doIngest && hasFrame) {
      if (viewFrame->seq != lastIngestedSeq) {
         diag_stage = 21;
         algo_process_frame(viewFrame, image_mode, flag_use_nuc);
         lastIngestedSeq = viewFrame->seq;
         diag_stage = 22;
      }
      doRender = true;
   } else if (doVisual && hasFrame) {
      if (viewFrame->seq != lastIngestedSeq) {
         // 从未处理过的新帧：正常处理
         algo_process_frame(viewFrame, image_mode, flag_use_nuc);
         lastIngestedSeq = viewFrame->seq;
      } else {
         // 暂停/切换模式：不推进时域历史，仅重算视觉场
         algo_recompute_visual(viewFrame, image_mode, flag_use_nuc);
      }
      doRender = true;
   }

   // 7) 绘制
   if (needDraw) {
      diag_stage = 25;
      if (!infoInited) {
         infoInited = true;
         if (!hasFrame) draw_empty_screen();
      }
      if (hasFrame) {
         if (doRender) render_image_dma();
         compute_readouts(now, stale, &g_last_ro);
         draw_hints(stale, g_last_ro.stat_ok);
         draw_info_bar(g_last_ro.stat_ok, g_last_ro.tmax, g_last_ro.tmin, g_last_ro.tavg);
         draw_cursor_overlay(cursor_mode != 2, g_last_ro.point_ok, g_last_ro.tpoint);
         draw_osd();
         shownSeq = viewFrame->seq;
         shownMs = viewFrame->ms;
      } else {
         compute_readouts(now, true, &g_last_ro);
         draw_info_bar(false, 0, 0, 0);
      }
      diag_stage = 27;
   } else if (doInfoOnly) {
      diag_stage = 26;
      if (hasFrame) compute_readouts(now, stale, &g_last_ro);
      draw_info_bar(g_last_ro.stat_ok, g_last_ro.tmax, g_last_ro.tmin, g_last_ro.tavg);
   }

   // 8) 清除已消费的重绘请求（最后一次读取时为防竞态只清已处理位）
   ui_redraw_bits &= (uint8_t)~bits;
   diag_stage = 28;
}

#endif
