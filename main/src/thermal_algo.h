// ============================================================================
// thermal_algo.h — v6.3 视觉增强链（纯 C++17，不依赖 Arduino，主机测试可直接编译）
//
// 处理顺序（全部在 32x32 原始测量温度场上完成，放大之前）：
//   Q8 测量帧 -> 自适应噪声估计 -> 自适应时域滤波 -> 软件 NUC -> 差值双边滤波
//   -> 置信度细节增强 -> 双层动态范围映射(Q12) -> 4x4 CLAHE 混合
//   -> EDGE+/BICUBIC/NEAREST 可分离插值 -> 180 色伪彩
//
// 测温数据与视觉数据彻底分离：本文件只读 ThermalFrame::q8，不修改测量帧；
// 所有输出只进入 g_twork/g_q12/fb 显示缓冲。
// ============================================================================
#ifndef THERMAL_ALGO_H
#define THERMAL_ALGO_H

#include <stdint.h>
#include <string.h>
#include <math.h>
#include "comm_bus.h"

#define VIEW_W 240
#define VIEW_H 240

enum {
    ALGO_MODE_STANDARD = 0,
    ALGO_MODE_AUTO     = 1,
    ALGO_MODE_SMOOTH   = 2,
    ALGO_MODE_HDR      = 3
};

// ---------------------------------------------------------------------------
// 算法状态（inline 变量，C++17）
// ---------------------------------------------------------------------------
inline int32_t  g_tflt[32][32];       // 时域滤波历史（纯滤波结果，不被 NUC 污染）
inline int32_t  g_prevRaw[32][32];    // 上一幅原始测量温度（噪声估计用）
inline int32_t  g_twork[32][32];      // 当前视觉输出温度场（Q8）
inline int16_t  g_nuc[32][32];        // 软件 NUC 偏置（Q8，int16，限幅 +-512）
inline uint16_t g_q12[32][32];        // 最终 Q12 显示亮度场（0..4095，CLAHE 之后，插值之前）
inline uint32_t g_invalid[32];        // 当前帧不可信像素位图（1=invalid）

inline bool     g_tflt_ok = false;
inline uint32_t g_prevMs = 0;
inline uint32_t g_prevSeq = 0;
inline int32_t  g_noiseQ8 = 512;      // 自适应单帧噪声估计（Q8）
inline int32_t  g_motionPixels = 0;   // 本帧被判为运动的像素数
inline int32_t  g_lastEstimate = 512; // 最近一次噪声估计原始值（诊断）

// 双层动态范围状态（Q8）
inline int32_t  g_floor = 0, g_low = 0, g_high = 1, g_ceil = 1;
inline bool     g_range_inited = false;
inline uint8_t  g_range_mode = 0xFF;
inline int32_t  g_rng_dark = 0, g_rng_bright = 0;
inline uint64_t g_scale1 = 0, g_scale2 = 0, g_scale3 = 0;
inline bool     g_rng_degenerate = false;

// CLAHE 状态：4x4 tile，32 bin，33 个节点（0..4096）
inline uint16_t g_cl_lut[4][4][33];
inline bool     g_cl_inited = false;
inline uint8_t  g_cl_mode = 0xFF;
inline uint8_t  g_clahe_weight = 0;   // 当前混合权重（/8）

// 可分离双三次插值表（240 组，横纵共用）与 4 行环形缓存
inline uint8_t  g_tbl_idx[VIEW_W][4];
inline int16_t  g_tbl_w[VIEW_W][4];
inline bool     g_tbl_ready = false;
inline int32_t  g_hbuf[4][VIEW_W];
inline int16_t  g_hslot[4] = {-1, -1, -1, -1};
inline uint16_t g_colmin[32], g_colmax[32];
inline int16_t  g_pair_r0 = -1, g_pair_r1 = -1;

inline int32_t q8_from_celsius(float c){ return (int32_t)lroundf((c + 273.15f) * 2560.0f); }
inline float   celsius_from_q8(int32_t q8){ return (float)q8 / 2560.0f - 273.15f; }

// ---------------------------------------------------------------------------
// 一次初始化：生成可分离双三次权重表（浮点只出现在这里）
// 240 输出位置 -> sourcePosition = (p+0.5)*32/240 - 0.5，Q8 权重和严格 256
// ---------------------------------------------------------------------------
inline void algo_init_tables(){
    if (g_tbl_ready) return;
    for (int p = 0; p < VIEW_W; p++) {
        double f = ((double)p + 0.5) * 32.0 / (double)VIEW_W - 0.5;
        if (f < 0.0) f = 0.0;
        if (f > 31.0) f = 31.0;
        int base = (int)floor(f);
        double t = f - (double)base;
        double t2 = t * t, t3 = t2 * t;
        double wf[4];
        wf[0] = 0.5 * (-t3 + 2.0 * t2 - t);
        wf[1] = 0.5 * ( 3.0 * t3 - 5.0 * t2 + 2.0);
        wf[2] = 0.5 * (-3.0 * t3 + 4.0 * t2 + t);
        wf[3] = 0.5 * ( t3 - t2);
        int sum = 0;
        for (int k = 0; k < 4; k++) {
            int ii = base - 1 + k;
            if (ii < 0) ii = 0;
            if (ii > 31) ii = 31;
            g_tbl_idx[p][k] = (uint8_t)ii;
            g_tbl_w[p][k] = (int16_t)lround(wf[k] * 256.0);
            sum += g_tbl_w[p][k];
        }
        g_tbl_w[p][1] = (int16_t)(g_tbl_w[p][1] + (256 - sum)); // 权重和严格 256
    }
    g_tbl_ready = true;
}

// 复位全部视觉状态（等价于重新开始观察一个新场景）
inline void algo_reset(){
    algo_init_tables();
    memset(g_tflt, 0, sizeof(g_tflt));
    memset(g_prevRaw, 0, sizeof(g_prevRaw));
    memset(g_twork, 0, sizeof(g_twork));
    memset(g_nuc, 0, sizeof(g_nuc));
    memset(g_q12, 0, sizeof(g_q12));
    memset(g_invalid, 0, sizeof(g_invalid));
    memset(g_cl_lut, 0, sizeof(g_cl_lut));
    for (int i = 0; i < 4; i++) g_hslot[i] = -1;
    g_pair_r0 = g_pair_r1 = -1;
    g_tflt_ok = false;
    g_prevMs = 0; g_prevSeq = 0;
    g_noiseQ8 = 512; g_motionPixels = 0; g_lastEstimate = 512;
    g_floor = g_low = g_ceil = 0; g_high = 1;
    g_range_inited = false; g_range_mode = 0xFF;
    g_rng_dark = g_rng_bright = 0;
    g_scale1 = g_scale2 = g_scale3 = 0;
    g_rng_degenerate = false;
    g_cl_inited = false; g_cl_mode = 0xFF; g_clahe_weight = 0;
}

inline void algo_nuc_reset(){
    memset(g_nuc, 0, sizeof(g_nuc));
}

inline bool algo_pixel_ok(int y, int x){
    return ((g_invalid[y] >> x) & 1u) == 0;
}

// ---------------------------------------------------------------------------
// 1) 自适应噪声估计（中位数/MAD + 空间噪声保护）
// ---------------------------------------------------------------------------
inline void algo_update_noise_estimate(const ThermalFrame* f){
    // 差值直方图：bin = clamp(64 + d/64, 0, 128)
    uint16_t hist[129];
    memset(hist, 0, sizeof(hist));
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            int32_t d = f->q8[y][x] - g_prevRaw[y][x];
            int b = 64 + d / 64;
            if (b < 0) b = 0;
            if (b > 128) b = 128;
            hist[b]++;
        }
    }
    // 1024 个样本的中位数
    int acc = 0, medBin = 64;
    for (int b = 0; b < 129; b++) { acc += hist[b]; if (acc >= 512) { medBin = b; break; } }
    int32_t medianDiff = (int32_t)(medBin - 64) * 64;

    uint16_t hist2[129];
    memset(hist2, 0, sizeof(hist2));
    int32_t motion = 0;
    const int32_t motionTh = 4 * g_noiseQ8;
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            int32_t d = f->q8[y][x] - g_prevRaw[y][x];
            int ad = d >= 0 ? d : -d;
            if (ad > motionTh) motion++;
            int32_t e = d - medianDiff;
            if (e < 0) e = -e;
            int b = e / 64;
            if (b > 128) b = 128;
            hist2[b]++;
        }
    }
    int madBin = 0; acc = 0;
    for (int b = 0; b < 129; b++) { acc += hist2[b]; if (acc >= 512) { madBin = b; break; } }
    int32_t estimate = madBin * 67 + 32;
    if (estimate < 96) estimate = 96;
    if (estimate > 3072) estimate = 3072;
    g_motionPixels = motion;

    bool skip = false;
    if (motion > 256) {
        // 单帧空间噪声估计：31x31 个 2x2 区域的对角差，抵消线性空间梯度
        uint16_t hs[129];
        memset(hs, 0, sizeof(hs));
        for (int y = 1; y < 32; y++) {
            for (int x = 1; x < 32; x++) {
                int32_t d = f->q8[y][x] + f->q8[y-1][x-1] - f->q8[y-1][x] - f->q8[y][x-1];
                if (d < 0) d = -d;
                int b = d / 64;
                if (b > 128) b = 128;
                hs[b]++;
            }
        }
        int sMed = 0; acc = 0;
        for (int b = 0; b < 129; b++) { acc += hs[b]; if (acc >= 481) { sMed = b; break; } }
        int32_t limit = sMed * 47 + 24;
        if (limit > 3072 || estimate > 2 * limit) {
            skip = true;
        } else if (estimate > limit) {
            estimate = limit;
        }
    }
    g_lastEstimate = estimate;
    if (skip) return; // 运动/纹理污染过大，暂不更新
    if (estimate > g_noiseQ8) g_noiseQ8 = (3 * g_noiseQ8 + estimate + 2) / 4; // 噪声上升快速跟随
    else                      g_noiseQ8 = (7 * g_noiseQ8 + estimate + 4) / 8; // 下降缓慢释放
    if (g_noiseQ8 < 64) g_noiseQ8 = 64;
}

// ---------------------------------------------------------------------------
// 2) 自适应时域滤波（dt 决定 alpha，slow/fast 之外直接跟随）
// ---------------------------------------------------------------------------
inline void algo_temporal_update(const ThermalFrame* f, uint8_t mode, uint32_t dt){
    if (dt > 750) { // 长时间暂停恢复/传感器恢复：直接用新帧初始化历史
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) g_tflt[y][x] = f->q8[y][x];
        return;
    }
    if (dt == 0) dt = 1;
    int32_t tau = (mode == ALGO_MODE_SMOOTH) ? 620 : 210;
    int32_t alpha = (int32_t)((256ULL * dt) / (uint32_t)(tau + (int32_t)dt));
    if (alpha < 1) alpha = 1;
    if (alpha > 256) alpha = 256;
    int32_t slow = 2 * g_noiseQ8;
    int32_t fast = 4 * g_noiseQ8;
    int32_t range = fast - slow;
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            int32_t cur = f->q8[y][x];
            int32_t diff = cur - g_tflt[y][x];
            int32_t ad = diff >= 0 ? diff : -diff;
            int32_t a;
            if (ad <= slow) a = alpha;
            else if (ad >= fast) a = 256;
            else a = alpha + ((256 - alpha) * (ad - slow)) / range;
            g_tflt[y][x] += div_round_sym(diff * a, 256);
        }
    }
}

// ---------------------------------------------------------------------------
// 3) 软件 NUC 学习：tflt 保持纯粹滤波结果，corrected=tflt-nuc 只在读取时应用
// ---------------------------------------------------------------------------
inline void algo_nuc_learn(uint8_t mode, bool nuc_on, int32_t motion){
    if (!nuc_on || mode == ALGO_MODE_STANDARD) return;
    if (motion < 32 || motion > 512) return;
    for (int y = 1; y < 31; y++) {
        for (int x = 1; x < 31; x++) {
            int32_t mn = g_tflt[y][x], mx = mn;
            int32_t sum8 = 0;
            for (int dy = -1; dy <= 1; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    if (dy == 0 && dx == 0) continue;
                    int32_t v = g_tflt[y + dy][x + dx];
                    if (v < mn) mn = v;
                    if (v > mx) mx = v;
                    sum8 += v;
                }
            }
            if (mx - mn > 1024) continue; // 局部 3x3 温差 >0.4°C：真实边缘，不学习
            int32_t avg8 = sum8 / 8;
            int32_t error = g_tflt[y][x] - avg8 - (int32_t)g_nuc[y][x];
            int32_t step = div_round_sym(error, 128);
            int32_t nn = (int32_t)g_nuc[y][x] + step;
            if (nn > 512) nn = 512;
            if (nn < -512) nn = -512;
            g_nuc[y][x] = (int16_t)nn;
        }
    }
}

// ---------------------------------------------------------------------------
// 4) 差值双边滤波 + 置信度自适应细节增强（完整 32x32）
//    读取源：g_tflt - nuc（增强模式）或 f->q8（STANDARD）
// ---------------------------------------------------------------------------
inline void algo_spatial_detail(const ThermalFrame* f, uint8_t mode){
    if (mode == ALGO_MODE_STANDARD) {
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) g_twork[y][x] = f->q8[y][x];
        return;
    }
    int32_t radius = g_noiseQ8 * 3;
    if (radius < 768) radius = 768;
    int32_t scale = 65536 / radius;
    int32_t detailExtra = (mode == ALGO_MODE_HDR) ? 144 : ((mode == ALGO_MODE_AUTO) ? 64 : 0);
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            int32_t center = g_tflt[y][x] - (int32_t)g_nuc[y][x];
            int64_t sum = 0;
            int32_t weight = 8 * 256;
            for (int dy = -1; dy <= 1; dy++) {
                int yy = y + dy;
                if (yy < 0 || yy > 31) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    if (dy == 0 && dx == 0) continue;
                    int xx = x + dx;
                    if (xx < 0 || xx > 31) continue;
                    int32_t nb = g_tflt[yy][xx] - (int32_t)g_nuc[yy][xx];
                    int32_t d = nb - center;
                    int32_t ad = d >= 0 ? d : -d;
                    if (ad >= radius) continue; // 明显边缘不参与平滑
                    int32_t sw = (dx == 0 || dy == 0) ? 2 : 1;
                    int32_t vw = 256 - (int32_t)(((int64_t)ad * scale) >> 8);
                    if (vw < 0) vw = 0;
                    if (vw > 256) vw = 256;
                    int32_t w = sw * vw;
                    sum += (int64_t)d * w;
                    weight += w;
                }
            }
            int32_t residual = (int32_t)(-sum / weight);
            int32_t ar = residual >= 0 ? residual : -residual;
            int32_t confidence = (int32_t)(((int64_t)ar * 768) / g_noiseQ8) - 128;
            if (confidence < 0) confidence = 0;
            if (confidence > 256) confidence = 256;
            int32_t gain = ((256 + detailExtra) * confidence) / 256;
            g_twork[y][x] = center - residual + (residual * gain) / 256;
        }
    }
}

// ---------------------------------------------------------------------------
// 5) 双层动态范围映射 -> g_q12（0..4095）
// ---------------------------------------------------------------------------
inline void algo_update_dynamic_range(uint8_t mode, uint32_t dt, bool advance, bool* out_reset){
    bool reset = false;
    if (mode == ALGO_MODE_STANDARD) {
        int32_t mn = 0, mx = 0;
        bool first = true;
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) {
                if (!algo_pixel_ok(y, x)) continue;
                int32_t v = g_twork[y][x];
                if (first) { mn = mx = v; first = false; }
                else { if (v < mn) mn = v; if (v > mx) mx = v; }
            }
        if (first) { // 所有像素无效：退回全图极值，保证画面仍可显示
            mn = mx = g_twork[0][0];
            for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) {
                int32_t v = g_twork[y][x];
                if (v < mn) mn = v; if (v > mx) mx = v;
            }
        }
        g_floor = g_low = mn;
        g_high = g_ceil = mx;
        g_range_mode = mode;
        g_range_inited = true;
        reset = true;
        if (out_reset) *out_reset = true;
    } else {
        // 维护最低 9 个 / 最高 9 个有效值（小型有序数组插入）
        int32_t lowArr[9], highArr[9];
        int nLow = 0, nHigh = 0;
        int32_t realMin = 0, realMax = 0;
        bool first = true;
        for (int y = 0; y < 32; y++) {
            for (int x = 0; x < 32; x++) {
                if (!algo_pixel_ok(y, x)) continue;
                int32_t v = g_twork[y][x];
                if (first) { realMin = realMax = v; first = false; }
                else { if (v < realMin) realMin = v; if (v > realMax) realMax = v; }
                // 升序插入 lowArr
                if (nLow < 9) {
                    int k = nLow; nLow++;
                    while (k > 0 && lowArr[k-1] > v) { lowArr[k] = lowArr[k-1]; k--; }
                    lowArr[k] = v;
                } else if (v < lowArr[8]) {
                    int k = 8;
                    while (k > 0 && lowArr[k-1] > v) { lowArr[k] = lowArr[k-1]; k--; }
                    lowArr[k] = v;
                }
                // 降序插入 highArr
                if (nHigh < 9) {
                    int k = nHigh; nHigh++;
                    while (k > 0 && highArr[k-1] < v) { highArr[k] = highArr[k-1]; k--; }
                    highArr[k] = v;
                } else if (v > highArr[8]) {
                    int k = 8;
                    while (k > 0 && highArr[k-1] < v) { highArr[k] = highArr[k-1]; k--; }
                    highArr[k] = v;
                }
            }
        }
        if (first) { // 没有有效像素：使用全图极值兜底
            realMin = realMax = g_twork[0][0];
            for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) {
                int32_t v = g_twork[y][x];
                if (v < realMin) realMin = v; if (v > realMax) realMax = v;
            }
            for (int k = 0; k < 9; k++) { lowArr[k] = realMin; highArr[k] = realMax; }
            nLow = nHigh = 9;
        }
        int idxL = (nLow < 9) ? (nLow - 1) : 8;
        int idxH = (nHigh < 9) ? (nHigh - 1) : 8;
        int32_t ninthLow = lowArr[idxL];
        int32_t ninthHigh = highArr[idxH];

        int32_t minWidth = (mode == ALGO_MODE_SMOOTH) ? (g_noiseQ8 * 3) : (g_noiseQ8 * 4);
        if (minWidth < 1280) minWidth = 1280;
        int32_t mid = (ninthLow + ninthHigh) / 2;
        int32_t w = ninthHigh - ninthLow;
        if (w < minWidth) w = minWidth;
        int32_t tLow = mid - w / 2;
        int32_t tHigh = tLow + w;
        int32_t tFloor = (realMin < tLow) ? realMin : tLow;
        int32_t tCeil  = (realMax > tHigh) ? realMax : tHigh;

        reset = (!g_range_inited) || (mode != g_range_mode) || (dt > 750) ||
                (tHigh < g_low) || (tLow > g_high);
        if (reset) {
            g_floor = tFloor; g_low = tLow; g_high = tHigh; g_ceil = tCeil;
        } else if (advance) {
            // 主范围：扩张跟 1/2，收缩跟 1/8
            g_low  += (tLow < g_low)   ? ((tLow - g_low) / 2)   : ((tLow - g_low) / 8);
            g_high += (tHigh > g_high) ? ((tHigh - g_high) / 2) : ((tHigh - g_high) / 8);
            // 最外层真实极值：扩张立即生效，收缩缓慢跟随
            if (tFloor < g_floor) g_floor = tFloor; else g_floor += (tFloor - g_floor) / 8;
            if (tCeil  > g_ceil)  g_ceil  = tCeil;  else g_ceil  += (tCeil  - g_ceil) / 8;
            // 维持 floor <= low <= high <= ceiling
            if (g_floor > g_low)  g_floor = g_low;
            if (g_ceil  < g_high) g_ceil  = g_high;
            if (g_low  < g_floor) g_low   = g_floor;
            if (g_high > g_ceil)  g_high  = g_ceil;
            if (g_high <= g_low)  g_high  = g_low + 1;
        }
        g_range_inited = true;
        g_range_mode = mode;
        if (out_reset) *out_reset = reset;
    }

    // 计算三段映射参数
    g_rng_degenerate = (g_ceil <= g_floor);
    int32_t width = g_high - g_low;
    if (width < 1) width = 1;
    int64_t dark = (int64_t)(g_low - g_floor) * 1024 / width;
    if (dark < 0) dark = 0;
    if (dark > 512) dark = 512;
    int64_t bright = (int64_t)(g_ceil - g_high) * 1024 / width;
    if (bright < 0) bright = 0;
    if (bright > 640) bright = 640;
    g_rng_dark = (int32_t)dark;
    g_rng_bright = (int32_t)bright;
    g_scale1 = (g_low > g_floor) ? (((uint64_t)g_rng_dark << 20) / (uint64_t)(g_low - g_floor)) : 0;
    g_scale2 = (((uint64_t)(4095 - g_rng_bright - g_rng_dark)) << 20) / (uint64_t)width;
    g_scale3 = (g_ceil > g_high) ? (((uint64_t)g_rng_bright << 20) / (uint64_t)(g_ceil - g_high)) : 0;

    // 映射
    if (g_rng_degenerate) {
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) g_q12[y][x] = 2048;
        return;
    }
    const int32_t mainTop = 4095 - g_rng_bright;
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            int32_t v = g_twork[y][x];
            int32_t out;
            if (v <= g_floor) out = 0;
            else if (v >= g_ceil) out = 4095;
            else if (v < g_low) {
                out = (int32_t)(((int64_t)(v - g_floor) * (int64_t)g_scale1) >> 20);
                if (out < 0) out = 0;
                if (out > g_rng_dark) out = g_rng_dark;
            } else if (v <= g_high) {
                out = g_rng_dark + (int32_t)(((int64_t)(v - g_low) * (int64_t)g_scale2) >> 20);
                if (out < g_rng_dark) out = g_rng_dark;
                if (out > mainTop) out = mainTop;
            } else {
                out = mainTop + (int32_t)(((int64_t)(v - g_high) * (int64_t)g_scale3) >> 20);
                if (out < mainTop) out = mainTop;
                if (out > 4095) out = 4095;
            }
            g_q12[y][x] = (uint16_t)out;
        }
    }
}

// ---------------------------------------------------------------------------
// 6) CLAHE：4x4 tile（每个 8x8=64 样本）、32 bin、33 节点、裁剪、余数均匀回填
//    结果与全局亮度按 AUTO 2/8、SMOOTH 1/8、HDR 5/8 混合后写回 g_q12
// ---------------------------------------------------------------------------
inline int algo_clahe_eval(const uint16_t* nodes, int br){
    int b = br >> 7;
    if (b < 0) b = 0;
    if (b > 31) b = 31;
    int frac = br - (b << 7);
    int a = nodes[b], c = nodes[b + 1];
    return a + (((c - a) * frac) >> 7);
}

inline void algo_clahe_apply(uint8_t mode, bool smooth, bool force_reset){
    int w8 = 0;
    if (mode == ALGO_MODE_AUTO) w8 = 2;
    else if (mode == ALGO_MODE_SMOOTH) w8 = 1;
    else if (mode == ALGO_MODE_HDR) w8 = 5;
    g_clahe_weight = (uint8_t)w8;
    if (w8 == 0) return;

    const int clip = (mode == ALGO_MODE_HDR) ? 6 : 4;
    bool reset = force_reset || !g_cl_inited || (mode != g_cl_mode) || !smooth;

    for (int tr = 0; tr < 4; tr++) {
        for (int tc = 0; tc < 4; tc++) {
            uint16_t bins[32];
            memset(bins, 0, sizeof(bins));
            for (int y = tr * 8; y < tr * 8 + 8; y++)
                for (int x = tc * 8; x < tc * 8 + 8; x++) {
                    int b = g_q12[y][x] >> 7;
                    if (b > 31) b = 31;
                    bins[b]++;
                }
            int excess = 0;
            for (int b = 0; b < 32; b++) {
                if (bins[b] > clip) { excess += (int)bins[b] - clip; bins[b] = (uint16_t)clip; }
            }
            uint16_t target[33];
            target[0] = 0;
            int remainder = 16;
            int total = 0;
            for (int b = 0; b < 32; b++) {
                remainder += excess;
                int add = (int)bins[b] + remainder / 32;
                remainder %= 32;
                total += add;
                target[b + 1] = (uint16_t)(total * 64);
            }
            target[32] = 4096;
            uint16_t* lut = g_cl_lut[tr][tc];
            if (reset) {
                memcpy(lut, target, sizeof(target));
            } else {
                for (int b = 0; b < 33; b++) lut[b] = (uint16_t)((lut[b] * 3 + target[b] + 2) / 4);
                lut[0] = 0;
                lut[32] = 4096;
            }
        }
    }
    g_cl_inited = true;
    g_cl_mode = mode;

    // 空间双线性（tile 中心坐标，权重 0..16）+ 与全局亮度混合
    for (int y = 0; y < 32; y++) {
        int py = 2 * y - 7;
        if (py < 0) py = 0;
        if (py > 48) py = 48;
        int row = py >> 4;
        if (row > 2) row = 2;
        int fy = py - row * 16;
        for (int x = 0; x < 32; x++) {
            int px = 2 * x - 7;
            if (px < 0) px = 0;
            if (px > 48) px = 48;
            int col = px >> 4;
            if (col > 2) col = 2;
            int fx = px - col * 16;
            int br = g_q12[y][x];
            int v00 = algo_clahe_eval(g_cl_lut[row][col], br);
            int v01 = algo_clahe_eval(g_cl_lut[row][col + 1], br);
            int v10 = algo_clahe_eval(g_cl_lut[row + 1][col], br);
            int v11 = algo_clahe_eval(g_cl_lut[row + 1][col + 1], br);
            int vt = v00 + ((v01 - v00) * fx) / 16;
            int vb = v10 + ((v11 - v10) * fx) / 16;
            int local = vt + ((vb - vt) * fy) / 16;
            int out = (br * (8 - w8) + local * w8) / 8;
            if (out < 0) out = 0;
            if (out > 4095) out = 4095;
            g_q12[y][x] = (uint16_t)out;
        }
    }
}

// ---------------------------------------------------------------------------
// 视觉 pass（空间 + 动态范围 + CLAHE），advance=false 时不推进任何时域状态
// ---------------------------------------------------------------------------
inline void algo_visual_pass(const ThermalFrame* f, uint8_t mode, bool advance, uint32_t dt){
    algo_spatial_detail(f, mode);
    bool rngReset = false;
    algo_update_dynamic_range(mode, dt, advance, &rngReset);
    algo_clahe_apply(mode, advance, rngReset || (dt > 750) || !advance);
}

// 完整处理一幅真实新帧（推进噪声/时域/NUC/动态范围/CLAHE 全部状态）
inline void algo_process_frame(const ThermalFrame* f, uint8_t mode, bool nuc_on){
    algo_init_tables();
    for (int y = 0; y < 32; y++) g_invalid[y] = f->clippedCols[y];

    if (!g_tflt_ok) {
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) { g_tflt[y][x] = f->q8[y][x]; g_prevRaw[y][x] = f->q8[y][x]; }
        g_tflt_ok = true;
        g_noiseQ8 = 512;
        g_motionPixels = 0;
        g_prevMs = f->ms;
        g_prevSeq = f->seq;
        algo_visual_pass(f, mode, true, 0);
        return;
    }

    uint32_t dt = (uint32_t)(f->ms - g_prevMs);
    algo_update_noise_estimate(f);              // 用上一帧原始数据估计噪声
    algo_temporal_update(f, mode, dt);          // 更新 tflt 历史
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++) g_prevRaw[y][x] = f->q8[y][x];
    algo_nuc_learn(mode, nuc_on, g_motionPixels); // NUC 只由 tflt 学习，不回写 tflt
    g_prevMs = f->ms;
    g_prevSeq = f->seq;
    algo_visual_pass(f, mode, true, dt);
}

// 不推进时域历史，仅用当前保留的历史/暂停帧重新计算视觉场（暂停时切换模式/NUC 用）
inline void algo_recompute_visual(const ThermalFrame* f, uint8_t mode, bool nuc_on){
    (void)nuc_on;
    algo_init_tables();
    for (int y = 0; y < 32; y++) g_invalid[y] = f->clippedCols[y];
    if (!g_tflt_ok) {
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) { g_tflt[y][x] = f->q8[y][x]; g_prevRaw[y][x] = f->q8[y][x]; }
        g_tflt_ok = true;
    }
    algo_visual_pass(f, mode, false, 0);
}

// ---------------------------------------------------------------------------
// 7) 可分离双三次 / EDGE+ / NEAREST 渲染
//    src: 32x32 Q12 亮度场（g_q12）；palette: 180 项 RGB565；
//    dst: 240x240 RGB565（行 0 对应屏幕上方，纵向保持原工程上下翻转）
// ---------------------------------------------------------------------------
inline int32_t* algo_hrow_get(int row, const uint16_t src[32][32]){
    int slot = row & 3;
    if (g_hslot[slot] != (int16_t)row) {
        int32_t* hr = g_hbuf[slot];
        const uint16_t* sr = src[row];
        for (int x = 0; x < VIEW_W; x++) {
            const uint8_t* ti = g_tbl_idx[x];
            const int16_t* tw = g_tbl_w[x];
            hr[x] = (int32_t)sr[ti[0]] * (int32_t)tw[0]
                  + (int32_t)sr[ti[1]] * (int32_t)tw[1]
                  + (int32_t)sr[ti[2]] * (int32_t)tw[2]
                  + (int32_t)sr[ti[3]] * (int32_t)tw[3];
        }
        g_hslot[slot] = (int16_t)row;
    }
    return g_hbuf[slot];
}

// 输出坐标 p(0..239) -> 源坐标 floor((2p+1)*16/240)（最近邻 / 触摸点温度）
inline int algo_out_to_src(int p){
    if (p < 0) p = 0;
    if (p > 239) p = 239;
    int s = ((2 * p + 1) * 16) / 240;
    if (s < 0) s = 0;
    if (s > 31) s = 31;
    return s;
}
// 源像素中心 -> 输出坐标（取整到最近输出像素）
inline int algo_src_to_out(int s){
    if (s < 0) s = 0;
    if (s > 31) s = 31;
    int p = ((2 * s + 1) * 15) / 4; // floor((s+0.5)*7.5)
    if (p < 0) p = 0;
    if (p > 239) p = 239;
    return p;
}
// 屏幕坐标（rotation1） -> 源像元。screenX∈[imgX,imgX+239]，screenY∈[imgY,imgY+239]
inline void algo_screen_to_source(int screenX, int screenY, int imgX, int imgY, int* srcX, int* srcY){
    int lx = screenX - imgX; if (lx < 0) lx = 0; if (lx > 239) lx = 239;
    int ly = screenY - imgY; if (ly < 0) ly = 0; if (ly > 239) ly = 239;
    int pv = 239 - ly;
    *srcX = algo_out_to_src(lx);
    *srcY = algo_out_to_src(pv);
}

inline void algo_resample_into(const uint16_t src[32][32], int mode, const uint16_t* palette, uint16_t* dst){
    algo_init_tables();
    if (mode == 0) { // NEAREST
        for (int dy = 0; dy < VIEW_H; dy++) {
            int pv = VIEW_H - 1 - dy;
            int sy = algo_out_to_src(pv);
            uint16_t* out = dst + dy * VIEW_W;
            const uint16_t* sr = src[sy];
            for (int x = 0; x < VIEW_W; x++) {
                int sx = algo_out_to_src(x);
                int v = sr[sx];
                out[x] = palette[(v * 180) >> 12];
            }
        }
        return;
    }
    bool edge = (mode == 2);
    g_pair_r0 = g_pair_r1 = -1;
    for (int dy = 0; dy < VIEW_H; dy++) {
        int pv = VIEW_H - 1 - dy;
        const uint8_t* ri = g_tbl_idx[pv];
        const int16_t* rw = g_tbl_w[pv];
        int32_t* r0 = algo_hrow_get(ri[0], src);
        int32_t* r1 = algo_hrow_get(ri[1], src);
        int32_t* r2 = algo_hrow_get(ri[2], src);
        int32_t* r3 = algo_hrow_get(ri[3], src);
        if (edge && (g_pair_r0 != (int16_t)ri[1] || g_pair_r1 != (int16_t)ri[2])) {
            g_pair_r0 = (int16_t)ri[1]; g_pair_r1 = (int16_t)ri[2];
            const uint16_t* sa = src[ri[1]];
            const uint16_t* sb = src[ri[2]];
            for (int c = 0; c < 32; c++) {
                uint16_t a = sa[c], b = sb[c];
                g_colmin[c] = (a < b) ? a : b;
                g_colmax[c] = (a > b) ? a : b;
            }
        }
        uint16_t* out = dst + dy * VIEW_W;
        for (int x = 0; x < VIEW_W; x++) {
            int32_t s = r0[x] * (int32_t)rw[0] + r1[x] * (int32_t)rw[1]
                      + r2[x] * (int32_t)rw[2] + r3[x] * (int32_t)rw[3];
            int32_t v = (s + 32768) >> 16;
            if (edge) {
                int c0 = g_tbl_idx[x][1], c1 = g_tbl_idx[x][2];
                int mn = g_colmin[c0] < g_colmin[c1] ? g_colmin[c0] : g_colmin[c1];
                int mx = g_colmax[c0] > g_colmax[c1] ? g_colmax[c0] : g_colmax[c1];
                if (v < mn) v = mn;
                if (v > mx) v = mx;
                if (v < 0) v = 0;
                if (v > 4095) v = 4095;
            } else {
                if (v < 0) v = 0;
                if (v > 4095) v = 4095;
            }
            out[x] = palette[(v * 180) >> 12];
        }
    }
    // 下一帧复用行缓存前使槽位失效（源内容可能改变）
    for (int i = 0; i < 4; i++) g_hslot[i] = -1;
}

#endif // THERMAL_ALGO_H
