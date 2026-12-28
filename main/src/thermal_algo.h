// ============================================================================
// thermal_algo.h — v6.5 视觉增强链（纯 C++17，不依赖 Arduino，主机测试可直接编译）
//
// 处理顺序（全部在 32x32 原始测量温度场上完成，放大之前）：
//   Q8 测量帧 -> 局部场景活动检测 -> 自适应噪声估计(排除无效像元) -> 自适应时域滤波
//   -> 局部运动约束的软件 NUC -> 差值双边滤波(排除无效邻居) + 置信度细节增强
//   -> 无效像元仅显示修复 -> 双层动态范围映射(Q12) -> 局部信噪比自适应 4x4 CLAHE
//   -> NEAREST/BICUBIC/EDGE+/EDGE PRO 可分离插值 -> 180 色伪彩
//
// 测温数据与视觉数据彻底分离：本文件只读 ThermalFrame::q8 / clippedCols，不修改测量帧；
// 所有输出只进入 g_twork/g_q12/fb 显示缓冲。
//
// v6.4 变更要点：
//   1) NUC 开关贯通整条视觉链（关闭即停止应用偏置，但保留历史偏置；清零才删除）
//   2) NUC 学习由「全局运动像素数」改为「逐像元局部场景活动 + 持续热点保护计数器」，
//      避免画面别处运动时把静止的真实小热点当成固定图案噪声学掉
//   3) 无效像元不参与噪声估计 / 时域滤波 / NUC 学习 / 双边滤波 / CLAHE 统计；
//      仅在显示链路用可信邻域修复，CLAHE 按有效样本数归一化
//   4) CLAHE 权重由每个 8x8 分区的局部信噪比决定，分区权重双线性插值 + 时间平滑
//   5) 新增 EDGE PRO：在 32x32 上预计算 Gx/Gy/G45/G135 方向与置信度，
//      输出阶段沿可信边缘方向插值并与 EDGE+ 结果按置信度混合（保留 EDGE+ 独立模式）
//   6) 热循环去除 64 位乘除：双边/细节/时域/NUC/动态范围映射全部 32 位定点
//   7) 弱热点运动响应：AUTO/HDR 死区收窄到 1.5x 噪声 ~ 3.5x 噪声，低对比度运动目标更快跟随
//   8) 空间联合运动检测（v6.5）：当前强残差 + 上一帧/前两帧/前三帧同号强残差 + 原始帧差，
//      4 帧线性轨迹确认移动的紧凑热点，命中像元与旧位置直接跟随（新位置保留、旧位置无残留）
//   9) 轻量级运动补偿时域滤波 MCTF（v6.5）：±2px/25 候选、16x16 稀疏采样、去均值截断 SAD、
//      最佳/次佳置信度、平坦场景拒绝；成功则对齐历史场，失败/不可信回退普通 EMA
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
inline int32_t  g_prevRaw[32][32];    // 上一幅原始测量温度（噪声/局部活动估计用）
inline int32_t  g_twork[32][32];      // 当前视觉输出温度场（Q8）
inline int16_t  g_nuc[32][32];        // 软件 NUC 偏置（Q8，int16，限幅 +-512）
inline uint16_t g_q12[32][32];        // 最终 Q12 显示亮度场（0..4095，CLAHE 之后，插值之前）
inline uint32_t g_invalid[32];        // 当前帧不可信像素位图（1=invalid）
inline uint32_t g_prevInvalid[32];    // 上一帧不可信像素位图

// NUC 局部活动与热点保护
inline uint8_t  g_localAct[32][32];   // 5x5 邻域近期场景变化活动能量（uint8，+16/次，约1s衰减；v6.5 省 1KB）
inline uint8_t  g_nucGuard[32][32];   // 持续静态偏差热点保护计数器（0..255）

// v6.5: 空间联合运动检测用的残差图历史（cur - 3x3邻域均值，Q8，int16 限幅）
//   g_resPrev = 上一帧，g_resPrev2 = 前两帧；3 帧线性轨迹一致性用于确认“移动的紧凑结构”
inline int16_t  g_resPrev[32][32];
inline int16_t  g_resPrev2[32][32];
inline int16_t  g_resPrev3[32][32];
inline int16_t  g_resCur[32][32];
inline uint32_t g_motionFastMask[32]; // 本帧由运动检测判定为立即跟随的像元位图

inline bool     g_tflt_ok = false;
inline uint32_t g_prevMs = 0;
inline uint32_t g_prevSeq = 0;
inline int32_t  g_noiseQ8 = 512;      // 自适应单帧噪声估计（Q8）
inline int32_t  g_motionPixels = 0;   // 本帧被判为运动的像素数（诊断）
inline int32_t  g_motionFastPixels = 0; // 空间联合运动检测命中并直接跟随的像素数（诊断）
// v6.5: 轻量级运动补偿时域滤波（MCTF）的全局位移估计结果（诊断/测试用）
inline int8_t   g_shiftX = 0;
inline int8_t   g_shiftY = 0;
inline int16_t  g_shiftConf = 0;      // 最佳/次佳匹配差异（Q8，0..256）
inline bool     g_shiftValid = false; // 本帧是否接受了非零全局位移补偿
inline bool     g_mctf_enable = true; // 全局运动补偿开关（默认开；测试可关闭做对照）
inline int32_t  g_lastEstimate = 512; // 最近一次噪声估计原始值（诊断）

// 双层动态范围状态（Q8）
inline int32_t  g_floor = 0, g_low = 0, g_high = 1, g_ceil = 1;
inline bool     g_range_inited = false;
inline uint8_t  g_range_mode = 0xFF;
inline int32_t  g_rng_dark = 0, g_rng_bright = 0;
inline uint32_t g_scale1 = 0, g_scale2 = 0, g_scale3 = 0;  // Q20 定点比例（32 位内乘法安全）
inline bool     g_rng_degenerate = false;

// CLAHE 状态：4x4 tile，32 bin，33 个节点（0..4096）
inline uint16_t g_cl_lut[4][4][33];
inline uint8_t  g_cl_wt[4][4];        // 每个 tile 的自适应混合权重 Q8（0..160，160=62.5%）
inline bool     g_cl_wt_init = false;
inline bool     g_cl_inited = false;
inline uint8_t  g_cl_mode = 0xFF;
inline uint8_t  g_clahe_weight = 0;   // 当前模式基础混合权重（/8，诊断用）

// 可分离双三次插值表（240 组，横纵共用）与 4 行环形缓存
inline uint8_t  g_tbl_idx[VIEW_W][4];
inline int16_t  g_tbl_w[VIEW_W][4];
inline uint16_t g_pos_q8[VIEW_W];     // 输出坐标 -> 源坐标（Q8，0..31*256）
inline bool     g_tbl_ready = false;
inline int32_t  g_hbuf[4][VIEW_W];
inline int16_t  g_hslot[4] = {-1, -1, -1, -1};
inline uint16_t g_colmin[32], g_colmax[32];
inline int16_t  g_pair_r0 = -1, g_pair_r1 = -1;

// EDGE PRO 方向场（源 32x32）：dir 0=不可信/平坦 1=水平边 2=垂直边 3=45°边 4=135°边
inline uint8_t  g_dir[32][32];
inline uint8_t  g_dirConf[32][32];    // 方向置信度 0..255
inline bool     g_dir_ready = false;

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
        g_pos_q8[p] = (uint16_t)lround(f * 256.0);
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
    memset(g_prevInvalid, 0, sizeof(g_prevInvalid));
    memset(g_localAct, 0, sizeof(g_localAct));
    memset(g_nucGuard, 0, sizeof(g_nucGuard));
    memset(g_resPrev, 0, sizeof(g_resPrev));
    memset(g_resPrev2, 0, sizeof(g_resPrev2));
    memset(g_resPrev3, 0, sizeof(g_resPrev3));
    memset(g_resCur, 0, sizeof(g_resCur));
    memset(g_motionFastMask, 0, sizeof(g_motionFastMask));
    memset(g_cl_lut, 0, sizeof(g_cl_lut));
    memset(g_cl_wt, 0, sizeof(g_cl_wt));
    memset(g_dir, 0, sizeof(g_dir));
    memset(g_dirConf, 0, sizeof(g_dirConf));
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
    g_cl_wt_init = false;
    g_dir_ready = false;
    g_shiftX = 0; g_shiftY = 0; g_shiftConf = 0; g_shiftValid = false;
    g_motionFastPixels = 0;
}

// 清零 NUC 历史偏置与热点保护计数（保留时域/噪声/动态范围等其余状态）
inline void algo_nuc_reset(){
    memset(g_nuc, 0, sizeof(g_nuc));
    memset(g_nucGuard, 0, sizeof(g_nucGuard));
}

inline bool algo_pixel_ok(int y, int x){
    return ((g_invalid[y] >> x) & 1u) == 0;
}

// 对称舍入除法（仅用于非热路径或除数为常量）
inline int32_t algo_div_round(int32_t num, int32_t den){
    if (num >= 0) return (num + den / 2) / den;
    return -(((-num) + den / 2) / den);
}

// ---------------------------------------------------------------------------
// 0) 局部场景活动检测（5x5 邻域近期原始帧变化能量，用于 NUC 局部运动约束）
//    仅统计当前帧与上一帧都可信的像元；变化阈值 = 2x 噪声
// ---------------------------------------------------------------------------
inline void algo_update_local_activity(const ThermalFrame* f){
    uint32_t chg[32];
    memset(chg, 0, sizeof(chg));
    int32_t th = 2 * g_noiseQ8;
    for (int y = 0; y < 32; y++) {
        uint32_t rowNow = g_invalid[y];
        uint32_t rowPrev = g_prevInvalid[y];
        uint32_t bits = 0;
        for (int x = 0; x < 32; x++) {
            uint32_t m = 1u << x;
            if ((rowNow & m) || (rowPrev & m)) continue;
            int32_t d = f->q8[y][x] - g_prevRaw[y][x];
            if (d >= th || d <= -th) bits |= m;
        }
        chg[y] = bits;
    }
    for (int y = 0; y < 32; y++) {
        uint32_t r = 0;
        int y0 = y - 2 < 0 ? 0 : y - 2;
        int y1 = y + 2 > 31 ? 31 : y + 2;
        for (int yy = y0; yy <= y1; yy++) r |= chg[yy];
        // 水平膨胀 2 像元（5x5 窗口）
        r |= (r << 1) | (r >> 1) | (r << 2) | (r >> 2);
        for (int x = 0; x < 32; x++) {
            uint8_t a = g_localAct[y][x];
            a = (uint8_t)(a - (a >> 3));            // 约 8 帧半衰期（≈1s@8fps）
            if ((r >> x) & 1u) a = (uint8_t)(a + 16);
            if (a > 255) a = 255;
            g_localAct[y][x] = a;
        }
    }
}

// ---------------------------------------------------------------------------
// 1) 自适应噪声估计（中位数/MAD + 空间噪声保护；排除不可信像元）
// ---------------------------------------------------------------------------
inline void algo_update_noise_estimate(const ThermalFrame* f){
    // 差值直方图：bin = clamp(64 + d/64, 0, 128)
    uint16_t hist[129];
    memset(hist, 0, sizeof(hist));
    int32_t total = 0;
    for (int y = 0; y < 32; y++) {
        uint32_t bad = g_invalid[y] | g_prevInvalid[y];
        for (int x = 0; x < 32; x++) {
            if ((bad >> x) & 1u) continue;
            int32_t d = f->q8[y][x] - g_prevRaw[y][x];
            int b = 64 + d / 64;
            if (b < 0) b = 0;
            if (b > 128) b = 128;
            hist[b]++;
            total++;
        }
    }
    if (total < 128) return; // 有效配对样本不足：保持上一次噪声估计
    int32_t half = (total + 1) / 2;
    int acc = 0, medBin = 64;
    for (int b = 0; b < 129; b++) { acc += hist[b]; if (acc >= half) { medBin = b; break; } }
    int32_t medianDiff = (int32_t)(medBin - 64) * 64;

    uint16_t hist2[129];
    memset(hist2, 0, sizeof(hist2));
    int32_t motion = 0;
    const int32_t motionTh = 4 * g_noiseQ8;
    for (int y = 0; y < 32; y++) {
        uint32_t bad = g_invalid[y] | g_prevInvalid[y];
        for (int x = 0; x < 32; x++) {
            if ((bad >> x) & 1u) continue;
            int32_t d = f->q8[y][x] - g_prevRaw[y][x];
            int32_t ad = d >= 0 ? d : -d;
            if (ad > motionTh) motion++;
            int32_t e = d - medianDiff;
            if (e < 0) e = -e;
            int b = e / 64;
            if (b > 128) b = 128;
            hist2[b]++;
        }
    }
    int madBin = 0; acc = 0;
    for (int b = 0; b < 129; b++) { acc += hist2[b]; if (acc >= half) { madBin = b; break; } }
    int32_t estimate = madBin * 67 + 32;
    if (estimate < 96) estimate = 96;
    if (estimate > 3072) estimate = 3072;
    g_motionPixels = motion;

    bool skip = false;
    if (motion > 256) {
        // 单帧空间噪声估计：2x2 对角差，只统计 4 个像元均可信的块，抵消线性空间梯度
        uint16_t hs[129];
        memset(hs, 0, sizeof(hs));
        int32_t quads = 0;
        for (int y = 1; y < 32; y++) {
            for (int x = 1; x < 32; x++) {
                if (((g_invalid[y] >> x) & 1u) || ((g_invalid[y-1] >> (x-1)) & 1u) ||
                    ((g_invalid[y-1] >> x) & 1u) || ((g_invalid[y] >> (x-1)) & 1u)) continue;
                int32_t d = f->q8[y][x] + f->q8[y-1][x-1] - f->q8[y-1][x] - f->q8[y][x-1];
                if (d < 0) d = -d;
                int b = d / 64;
                if (b > 128) b = 128;
                hs[b]++;
                quads++;
            }
        }
        if (quads >= 64) {
            int32_t qhalf = (quads + 1) / 2;
            int sMed = 0; acc = 0;
            for (int b = 0; b < 129; b++) { acc += hs[b]; if (acc >= qhalf) { sMed = b; break; } }
            int32_t limit = sMed * 47 + 24;
            if (limit > 3072 || estimate > 2 * limit) {
                skip = true;
            } else if (estimate > limit) {
                estimate = limit;
            }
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
//    v6.4：AUTO/HDR 死区收窄到 1.5x~3.5x 噪声，弱热点/低对比运动更快跟随；
//          SMOOTH 保持 2x~4x 噪声以获得最强降噪
//    v6.5：增加空间联合运动检测（空间残差局部极值 + 原始帧差 + 上一帧相邻位置
//          同号强残差且反号变化 = 紧凑结构正在移动），命中时 alpha=256 直接跟随，
//          解决高噪声下 1°C 单像元移动热点被平均掉、旧位置拖影的问题；
//          旧位置检测到“结构离开”（上一帧强残差 + 当前反号强变化）同样直接跟随
//    无效像元不更新历史；由无效恢复为有效的像元直接用当前值重建历史
// ---------------------------------------------------------------------------
// 计算当前帧空间残差图（cur - 有效 3x3 邻域均值）
inline void algo_compute_residual_map(const ThermalFrame* f, int16_t out[32][32]){
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            if (!algo_pixel_ok(y, x)) { out[y][x] = 0; continue; }
            int32_t sum = 0;
            int cnt = 0;
            for (int dy = -1; dy <= 1; dy++) {
                int yy = y + dy;
                if (yy < 0 || yy > 31) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    if (dy == 0 && dx == 0) continue;
                    int xx = x + dx;
                    if (xx < 0 || xx > 31) continue;
                    if (!algo_pixel_ok(yy, xx)) continue;
                    sum += f->q8[yy][xx];
                    cnt++;
                }
            }
            if (cnt < 3) { out[y][x] = 0; continue; }
            int32_t res = f->q8[y][x] - sum / cnt;
            if (res > 30000) res = 30000;
            if (res < -30000) res = -30000;
            out[y][x] = (int16_t)res;
        }
    }
}

// v6.5: 空间联合运动检测（在 32x32 原始分辨率上）
//   条件：当前像元是局部强残差（|cur-avg8| >= 1.25x噪声）且原始值同号大幅变化；
//         在 3x3 邻域存在某个位移方向 (dy,dx)，使得
//           上一帧 (y+dy, x+dx)、前两帧 (y+2dy, x+2dx)、前三帧 (y+3dy, x+3dx)
//           均有同号强残差 —— 同一紧凑结构（热点/冷点）连续 4 帧沿直线移动的证据
//         （4 帧轨迹把纯噪声下的误触发压到约 1% 像元以下）；
//   命中后同时把当前像元与上一位置 (y+dy,x+dx) 标记为立即跟随（alpha=256），
//   新位置不丢失、旧位置不残留。纯噪声下 3 帧轨迹 + 同号约束使误触发很低。
inline void algo_detect_motion_mask(const ThermalFrame* f){
    memset(g_motionFastMask, 0, sizeof(g_motionFastMask));
    g_motionFastPixels = 0;
    const int32_t mTh = g_noiseQ8 + (g_noiseQ8 >> 2);       // 1.25x 噪声
    const int32_t mThNb = mTh - (mTh >> 2);                 // 0.94x 噪声
    for (int y = 0; y < 32; y++) {
        uint32_t invNow = g_invalid[y];
        uint32_t invPrev = g_prevInvalid[y];
        for (int x = 0; x < 32; x++) {
            uint32_t m = 1u << x;
            if ((invNow | invPrev) & m) continue;
            int32_t resC = (int32_t)g_resCur[y][x];
            int32_t absRes = resC >= 0 ? resC : -resC;
            if (absRes < mTh) continue;
            int32_t s = resC > 0 ? 1 : -1;
            int32_t dRaw = f->q8[y][x] - g_prevRaw[y][x];
            if (dRaw * s < mThNb) continue;                 // 当前像元原始值同号增强
            bool found = false;
            int bdy = 0, bdx = 0;
            for (int dy = -1; dy <= 1 && !found; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    if (dy == 0 && dx == 0) continue;
                    int oy = y + dy, ox = x + dx;
                    if (oy < 0 || oy > 31 || ox < 0 || ox > 31) continue;
                    if ((g_prevInvalid[oy] >> ox) & 1u) continue;
                    int32_t p1 = (int32_t)g_resPrev[oy][ox];
                    if (p1 * s < mThNb) continue;           // 上一帧同位置（旧位置）同号强残差
                    int py = y + 2 * dy, px = x + 2 * dx;
                    if (py < 0 || py > 31 || px < 0 || px > 31) continue;
                    int32_t p2 = (int32_t)g_resPrev2[py][px];
                    if (p2 * s < mThNb) continue;           // 前两帧更早位置同号强残差（线性轨迹）
                    int qy = y + 3 * dy, qx = x + 3 * dx;
                    if (qy < 0 || qy > 31 || qx < 0 || qx > 31) continue;
                    int32_t p3 = (int32_t)g_resPrev3[qy][qx];
                    if (p3 * s < mThNb) continue;           // 前三帧同号强残差（4 帧直线轨迹）
                    found = true; bdy = dy; bdx = dx;
                    break;
                }
            }
            if (found) {
                g_motionFastMask[y] |= m;
                int oy = y + bdy, ox = x + bdx;
                g_motionFastMask[oy] |= (1u << ox);         // 旧位置同时快速清除残影
                g_motionFastPixels += 2;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 2b) 轻量级全局运动补偿（MCTF）：手持移动时把上一帧历史对齐到当前帧坐标
//     * 搜索范围 dx,dy ∈ [-2,2] 共 25 个候选
//     * 16x16 稀疏采样（奇数坐标，256 个样本）
//     * 去除整体温度偏移（两帧采样均值分别扣除）
//     * 截断 SAD 代价（|差值| 上限 4x 噪声，抑制孤立热点主导匹配）
//     * 最佳 / 次佳匹配比较得到可信度；平坦场景（纹理低于噪声）直接拒绝
//     * 任一步失败/置信度不足 → 回退普通 EMA（不做坐标变换，不产生重影）
// ---------------------------------------------------------------------------
inline bool algo_estimate_global_shift(const ThermalFrame* f, int8_t* oDx, int8_t* oDy, int16_t* oConf){
    *oDx = 0; *oDy = 0; *oConf = 0;
    // 采样网格：x,y = 1,3,5,...,31（16x16）
    int32_t sumCur = 0;
    int nCur = 0;
    for (int gy = 1; gy < 32; gy += 2) {
        for (int gx = 1; gx < 32; gx += 2) {
            if (!algo_pixel_ok(gy, gx)) continue;
            sumCur += f->q8[gy][gx];
            nCur++;
        }
    }
    if (nCur < 96) return false;
    int32_t meanCur = sumCur / nCur;
    // 纹理强度（平均绝对偏差）：平坦高噪声场景拒绝不可信位移
    int32_t devSum = 0;
    for (int gy = 1; gy < 32; gy += 2)
        for (int gx = 1; gx < 32; gx += 2) {
            if (!algo_pixel_ok(gy, gx)) continue;
            int32_t d = f->q8[gy][gx] - meanCur;
            devSum += d >= 0 ? d : -d;
        }
    int32_t devAvg = devSum / nCur;
    if (devAvg < g_noiseQ8) return false; // 纹理不足以可靠配准

    int32_t trunc = g_noiseQ8 * 4;
    if (trunc < 64) trunc = 64;
    int32_t bestCost = 0x7FFFFFFF, secondCost = 0x7FFFFFFF;
    int bdx = 0, bdy = 0;
    for (int dy = -2; dy <= 2; dy++) {
        for (int dx = -2; dx <= 2; dx++) {
            int32_t sumPrev = 0;
            int n = 0;
            for (int gy = 1; gy < 32; gy += 2) {
                int sy = gy + dy;
                if (sy < 0 || sy > 31) continue;
                for (int gx = 1; gx < 32; gx += 2) {
                    if (!algo_pixel_ok(gy, gx)) continue;
                    int sx = gx + dx;
                    if (sx < 0 || sx > 31) continue;
                    if ((g_prevInvalid[sy] >> sx) & 1u) continue;
                    sumPrev += g_prevRaw[sy][sx];
                    n++;
                }
            }
            if (n < 96) continue;
            int32_t meanPrev = sumPrev / n;
            int32_t cost = 0;
            for (int gy = 1; gy < 32; gy += 2) {
                int sy = gy + dy;
                if (sy < 0 || sy > 31) continue;
                for (int gx = 1; gx < 32; gx += 2) {
                    if (!algo_pixel_ok(gy, gx)) continue;
                    int sx = gx + dx;
                    if (sx < 0 || sx > 31) continue;
                    if ((g_prevInvalid[sy] >> sx) & 1u) continue;
                    int32_t d = (f->q8[gy][gx] - meanCur) - (g_prevRaw[sy][sx] - meanPrev);
                    if (d < 0) d = -d;
                    if (d > trunc) d = trunc;
                    cost += d;
                }
            }
            int32_t score = (int32_t)(((int64_t)cost * 256) / n); // 每样本归一化（Q8）
            if (score < bestCost) {
                secondCost = bestCost;
                bestCost = score;
                bdx = dx; bdy = dy;
            } else if (score < secondCost) {
                secondCost = score;
            }
        }
    }
    if (secondCost == 0x7FFFFFFF) return false;
    if (bdx == 0 && bdy == 0) return false; // 最佳为不位移：无需补偿
    // 最佳/次佳差异（Q8，256 = 次佳代价比最佳高 100%）
    int32_t imp = (int32_t)(((int64_t)(secondCost - bestCost) * 256) / (secondCost + 1));
    if (imp < 10) return false; // 差异不足（约 4%）：不可信，回退普通 EMA
    *oDx = (int8_t)bdx; *oDy = (int8_t)bdy;
    *oConf = (int16_t)(imp > 256 ? 256 : imp);
    return true;
}

// 将历史滤波场 g_tflt 按全局位移 (dx,dy) 原地平移对齐：
//   new(y,x) = old(y+dy, x+dx)（越界/上一帧无效/当前无效 → 用当前原始值直接重建）
// 按“从不会被后续覆盖的方向”遍历，原地完成，无需额外 4KB 缓冲
inline void algo_warp_history(const ThermalFrame* f, int dx, int dy){
    int yStart = (dy < 0) ? 31 : 0;
    int yEnd   = (dy < 0) ? -1 : 32;
    int yStep  = (dy < 0) ? -1 : 1;
    for (int y = yStart; y != yEnd; y += yStep) {
        int sy = y + dy;
        if (sy < 0 || sy > 31) {
            for (int x = 0; x < 32; x++) g_tflt[y][x] = f->q8[y][x];
            continue;
        }
        if (dx > 0) {
            for (int x = 0; x < 32; x++) {
                int sx = x + dx;
                if (sx > 31 || ((g_prevInvalid[sy] >> sx) & 1u) || ((g_invalid[y] >> x) & 1u))
                    g_tflt[y][x] = f->q8[y][x];
                else
                    g_tflt[y][x] = g_tflt[sy][sx];
            }
        } else if (dx < 0) {
            for (int x = 31; x >= 0; x--) {
                int sx = x + dx;
                if (sx < 0 || ((g_prevInvalid[sy] >> sx) & 1u) || ((g_invalid[y] >> x) & 1u))
                    g_tflt[y][x] = f->q8[y][x];
                else
                    g_tflt[y][x] = g_tflt[sy][sx];
            }
        } else {
            for (int x = 0; x < 32; x++) {
                if (((g_prevInvalid[sy] >> x) & 1u) || ((g_invalid[y] >> x) & 1u))
                    g_tflt[y][x] = f->q8[y][x];
                else
                    g_tflt[y][x] = g_tflt[sy][x];
            }
        }
    }
}

inline void algo_temporal_update(const ThermalFrame* f, uint8_t mode, uint32_t dt){
    if (dt > 750) { // 长时间暂停恢复/传感器恢复：直接用新帧初始化历史
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) g_tflt[y][x] = f->q8[y][x];
        memset(g_motionFastMask, 0, sizeof(g_motionFastMask));
        g_motionFastPixels = 0;
        g_shiftX = 0; g_shiftY = 0; g_shiftConf = 0; g_shiftValid = false;
        return;
    }
    if (dt == 0) dt = 1;
    int32_t tau = (mode == ALGO_MODE_SMOOTH) ? 620 : 210;
    int32_t alpha = (int32_t)((256u * (uint32_t)dt) / (uint32_t)(tau + (int32_t)dt));
    if (alpha < 1) alpha = 1;
    if (alpha > 256) alpha = 256;
    int32_t slow, fast;
    if (mode == ALGO_MODE_SMOOTH) {
        slow = 2 * g_noiseQ8;
        fast = 4 * g_noiseQ8;
    } else {
        slow = g_noiseQ8 + (g_noiseQ8 >> 1); // 1.5x 噪声
        fast = g_noiseQ8 * 7 / 2;            // 3.5x 噪声
    }
    int32_t range = fast - slow;
    if (range < 1) range = 1;
    // 全局运动补偿（MCTF）：先估计全局位移并对齐历史滤波场；失败则不做变换（回退普通 EMA）
    g_shiftValid = false; g_shiftX = 0; g_shiftY = 0; g_shiftConf = 0;
    {
        int8_t sdx = 0, sdy = 0;
        int16_t sconf = 0;
        if (g_mctf_enable && algo_estimate_global_shift(f, &sdx, &sdy, &sconf)) {
            algo_warp_history(f, (int)sdx, (int)sdy);
            g_shiftX = sdx; g_shiftY = sdy; g_shiftConf = sconf; g_shiftValid = true;
        }
    }
    // 空间联合运动检测（在 32x32 上生成快速跟随位图；命中像元及其上一位置直接跟随）
    algo_detect_motion_mask(f);
    for (int y = 0; y < 32; y++) {
        uint32_t invNow = g_invalid[y];
        uint32_t invPrev = g_prevInvalid[y];
        uint32_t fastRow = g_motionFastMask[y];
        for (int x = 0; x < 32; x++) {
            uint32_t m = 1u << x;
            int32_t cur = f->q8[y][x];
            if (invNow & m) continue;                 // 无效：保留原历史，不吸收坏值
            if (invPrev & m) { g_tflt[y][x] = cur; continue; } // 刚从无效恢复：直接重建
            int32_t diff = cur - g_tflt[y][x];
            int32_t ad = diff >= 0 ? diff : -diff;
            int32_t a;
            if (ad <= slow) a = alpha;
            else if (ad >= fast) a = 256;
            else a = alpha + ((256 - alpha) * (ad - slow)) / range;
            if ((fastRow & m) && a < 256) a = 256;    // 运动检测命中：新位置立即跟随/旧位置立即清除

            int32_t prod = diff * a;                  // |diff|<8M 时 32 位安全
            g_tflt[y][x] += (prod >= 0) ? ((prod + 128) >> 8) : -(((-prod) + 128) >> 8);
        }
    }
}

// ---------------------------------------------------------------------------
// 3) 局部运动约束的软件 NUC 学习
//    * tflt 保持纯粹滤波结果，只学习不写回
//    * 学习门控：当前像元 5x5 邻域近期必须有真实场景变化（g_localAct）
//      —— 画面别处运动不再导致静止小热点被误学
//    * 持续热点保护计数器 g_nucGuard：静态持续偏差（真实热点/结构）累计后禁止学习；
//      邻域出现强烈局部运动时快速释放
//    * 无效像元及其 8 邻域不参与学习
// ---------------------------------------------------------------------------
#define NUC_ACT_MIN     16    // 对应旧 256（活动能量缩放 1/16 后）
#define NUC_ACT_STRONG  64    // 对应旧 1024
#define NUC_GUARD_MAX   24
#define NUC_GUARD_TH    160

inline void algo_nuc_learn(uint8_t mode, bool nuc_on){
    if (!nuc_on || mode == ALGO_MODE_STANDARD) return;
    for (int y = 1; y < 31; y++) {
        for (int x = 1; x < 31; x++) {
            if (!algo_pixel_ok(y, x)) continue;
            int32_t center = g_tflt[y][x] - (int32_t)g_nuc[y][x];
            int32_t mn = center, mx = center;
            int32_t sum8 = 0;
            bool nbsOk = true;
            for (int dy = -1; dy <= 1 && nbsOk; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    if (dy == 0 && dx == 0) continue;
                    if (!algo_pixel_ok(y + dy, x + dx)) { nbsOk = false; break; }
                    int32_t v = g_tflt[y + dy][x + dx] - (int32_t)g_nuc[y + dy][x + dx];
                    if (v < mn) mn = v;
                    if (v > mx) mx = v;
                    sum8 += v;
                }
            }
            if (!nbsOk) continue;
            // 校正后温度场 (tflt - nuc) 相对 8 邻域均值的残差（包含 avg(nuc) 项，
            // 对棋盘格等高频固定图案也能收敛到真实偏置）
            int32_t avg8 = (sum8 >= 0) ? ((sum8 + 4) >> 3) : -(((-sum8) + 4) >> 3);
            int32_t error = center - avg8;
            int32_t ae = error >= 0 ? error : -error;
            uint8_t act = g_localAct[y][x];
            uint8_t gd = g_nucGuard[y][x];
            if (act >= NUC_ACT_MIN) {
                // 该像元邻域有真实局部运动：逐步释放保护（强运动释放更快）
                if (act >= NUC_ACT_STRONG) gd = (gd > 8) ? (uint8_t)(gd - 8) : 0;
                else if (gd > 0) gd--;
            } else {
                // 完全静止的局部邻域：持续偏差累计为热点保护
                if (ae > NUC_GUARD_TH) { if (gd < 255) gd++; }
                else if (gd > 0) gd--;
            }
            g_nucGuard[y][x] = gd;

            if (act < NUC_ACT_MIN) continue;      // 该像元邻域无局部运动：不学习
            if (gd > NUC_GUARD_MAX) continue;     // 持续静态偏差：热点保护
            if (mx - mn > 1024) continue;          // 局部 3x3 温差 >0.4°C：真实边缘，不学习
            int32_t step = (error >= 0) ? ((error + 64) >> 7) : -(((-error) + 64) >> 7);
            int32_t nn = (int32_t)g_nuc[y][x] + step;
            if (nn > 512) nn = 512;
            if (nn < -512) nn = -512;
            g_nuc[y][x] = (int16_t)nn;
        }
    }
}

// ---------------------------------------------------------------------------
// 4) 差值双边滤波 + 置信度自适应细节增强（完整 32x32，全部 32 位定点）
//    * NUC 开关贯通：corrected = tflt - (nuc_on ? nuc : 0)
//    * 不可信邻居不参与双边加权；不可信中心不参与计算（由 algo_fill_invalid_display 显示修复）
// ---------------------------------------------------------------------------
inline void algo_fill_invalid_display(){
    // 仅显示用途：用可信邻域修复不可信像元（3x3 -> 5x5 -> 7x7 环，找不到则用全局可信均值）
    uint32_t missing[32];
    memset(missing, 0, sizeof(missing));
    bool anyMissing = false;
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            if (algo_pixel_ok(y, x)) continue;
            int32_t acc = 0;
            int cnt = 0;
            for (int rad = 1; rad <= 3 && cnt == 0; rad++) {
                for (int dy = -rad; dy <= rad; dy++) {
                    int yy = y + dy;
                    if (yy < 0 || yy > 31) continue;
                    for (int dx = -rad; dx <= rad; dx++) {
                        int ax = dx < 0 ? -dx : dx;
                        int ay = dy < 0 ? -dy : dy;
                        if ((ax > ay ? ax : ay) != rad) continue; // 只取当前环
                        int xx = x + dx;
                        if (xx < 0 || xx > 31) continue;
                        if (!algo_pixel_ok(yy, xx)) continue;
                        acc += g_twork[yy][xx];
                        cnt++;
                    }
                }
            }
            if (cnt > 0) {
                g_twork[y][x] = (acc >= 0) ? ((acc + cnt / 2) / cnt) : -(((-acc) + cnt / 2) / cnt);
            } else {
                g_twork[y][x] = 0;
                missing[y] |= (1u << x);
                anyMissing = true;
            }
        }
    }
    if (anyMissing) {
        int32_t sum = 0, n = 0;
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++)
                if (algo_pixel_ok(y, x)) { sum += g_twork[y][x]; n++; }
        int32_t mean = (n > 0) ? (sum / n) : 0;
        for (int y = 0; y < 32; y++) {
            uint32_t bits = missing[y];
            for (int x = 0; x < 32; x++) if ((bits >> x) & 1u) g_twork[y][x] = mean;
        }
    }
}

inline void algo_spatial_detail(const ThermalFrame* f, uint8_t mode, bool nuc_on){
    if (mode == ALGO_MODE_STANDARD) {
        for (int y = 0; y < 32; y++) {
            uint32_t inv = g_invalid[y];
            for (int x = 0; x < 32; x++)
                if (!((inv >> x) & 1u)) g_twork[y][x] = f->q8[y][x];
        }
        algo_fill_invalid_display();
        return;
    }
    int32_t radius = g_noiseQ8 * 3;
    if (radius < 768) radius = 768;
    int32_t scale = 65536 / radius;
    int32_t detailExtra = (mode == ALGO_MODE_HDR) ? 144 : ((mode == ALGO_MODE_AUTO) ? 64 : 0);
    for (int y = 0; y < 32; y++) {
        uint32_t inv = g_invalid[y];
        for (int x = 0; x < 32; x++) {
            if ((inv >> x) & 1u) continue; // 不可信中心留待显示修复
            int32_t center = g_tflt[y][x] - (nuc_on ? (int32_t)g_nuc[y][x] : 0);
            int32_t sum = 0;
            int32_t weight = 8 * 256;
            for (int dy = -1; dy <= 1; dy++) {
                int yy = y + dy;
                if (yy < 0 || yy > 31) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    if (dy == 0 && dx == 0) continue;
                    int xx = x + dx;
                    if (xx < 0 || xx > 31) continue;
                    if ((g_invalid[yy] >> xx) & 1u) continue; // 不可信邻居不参与双边
                    int32_t nb = g_tflt[yy][xx] - (nuc_on ? (int32_t)g_nuc[yy][xx] : 0);
                    int32_t d = nb - center;
                    int32_t ad = d >= 0 ? d : -d;
                    if (ad >= radius) continue; // 明显边缘不参与平滑
                    int32_t sw = (dx == 0 || dy == 0) ? 2 : 1;
                    int32_t vw = 256 - (int32_t)(((uint32_t)ad * (uint32_t)scale) >> 8);
                    if (vw < 0) vw = 0;
                    if (vw > 256) vw = 256;
                    int32_t w = sw * vw;
                    sum += d * w;           // |sum| <= 8 * radius * 512 < 3.8e7
                    weight += w;
                }
            }
            int32_t residual = -sum / weight;
            int32_t ar = residual >= 0 ? residual : -residual;
            int32_t confidence = (ar * 768) / g_noiseQ8 - 128;
            if (confidence < 0) confidence = 0;
            if (confidence > 256) confidence = 256;
            int32_t gain = ((256 + detailExtra) * confidence) >> 8;
            g_twork[y][x] = center - residual + (residual * gain) / 256;
        }
    }
    algo_fill_invalid_display();
}

// ---------------------------------------------------------------------------
// 5) 双层动态范围映射 -> g_q12（0..4095）；仅用可信像元统计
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
                if (v < mn) mn = v;
                if (v > mx) mx = v;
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
            uint32_t inv = g_invalid[y];
            for (int x = 0; x < 32; x++) {
                if ((inv >> x) & 1u) continue;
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
                if (v < realMin) realMin = v;
                if (v > realMax) realMax = v;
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

    // 计算三段映射参数（Q20，范围受 dark<=512 / bright<=640 限制，32 位乘积不会溢出）
    g_rng_degenerate = (g_ceil <= g_floor);
    int32_t width = g_high - g_low;
    if (width < 1) width = 1;
    int32_t dark = (int32_t)(((int32_t)(g_low - g_floor) * 1024) / width);
    if (dark < 0) dark = 0;
    if (dark > 512) dark = 512;
    int32_t bright = (int32_t)(((int32_t)(g_ceil - g_high) * 1024) / width);
    if (bright < 0) bright = 0;
    if (bright > 640) bright = 640;
    g_rng_dark = dark;
    g_rng_bright = bright;
    g_scale1 = (g_low > g_floor) ? (((uint32_t)g_rng_dark << 20) / (uint32_t)(g_low - g_floor)) : 0;
    g_scale2 = (((uint32_t)(4095 - g_rng_bright - g_rng_dark)) << 20) / (uint32_t)width;
    g_scale3 = (g_ceil > g_high) ? (((uint32_t)g_rng_bright << 20) / (uint32_t)(g_ceil - g_high)) : 0;

    // 映射（32 位乘法：各区间 (v-端点)*scale <= 区间宽度*scale <= 端点量程<<20 < 2^32）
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
                out = (int32_t)(((uint32_t)(v - g_floor) * g_scale1) >> 20);
                if (out < 0) out = 0;
                if (out > g_rng_dark) out = g_rng_dark;
            } else if (v <= g_high) {
                out = g_rng_dark + (int32_t)(((uint32_t)(v - g_low) * g_scale2) >> 20);
                if (out < g_rng_dark) out = g_rng_dark;
                if (out > mainTop) out = mainTop;
            } else {
                out = mainTop + (int32_t)(((uint32_t)(v - g_high) * g_scale3) >> 20);
                if (out < mainTop) out = mainTop;
                if (out > 4095) out = 4095;
            }
            g_q12[y][x] = (uint16_t)out;
        }
    }
}

// ---------------------------------------------------------------------------
// 6) 局部信噪比自适应 CLAHE：4x4 tile（每个 8x8）、32 bin、33 节点
//    * 直方图只统计可信像元，按有效样本数归一化到 0..4096；tile 无有效样本时用恒等 LUT
//    * 每个 tile 依据局部信噪比计算混合权重：
//        平坦高噪声 0~12.5%，低温差有效结构 25~37.5%，清晰边缘 37.5~50%，高动态细节 50~62.5%
//      （以 HDR 的 5/8 上限为基准，AUTO 2/8、SMOOTH 1/8 按比例缩放）
//    * tile 权重同样做双线性空间插值 + 3:1 时间平滑，避免 8x8 分区边界
// ---------------------------------------------------------------------------
inline int algo_clahe_eval(const uint16_t* nodes, int br){
    int b = br >> 7;
    if (b < 0) b = 0;
    if (b > 31) b = 31;
    int frac = br - (b << 7);
    int a = nodes[b], c = nodes[b + 1];
    return a + (((c - a) * frac) >> 7);
}

// 局部信噪比 -> HDR 基准混合比例 Q8（0..160，160=62.5%）
inline uint8_t algo_clahe_snr_weight(int32_t span, int32_t gradMean){
    int32_t sig = span;
    int32_t g4 = gradMean * 4;
    if (g4 > sig) sig = g4;
    // rQ6 = sig / noise（Q6，64 = 1.0）
    int32_t rq = (int32_t)((sig * 64 + (g_noiseQ8 >> 1)) / g_noiseQ8);
    if (rq < 0) rq = 0;
    if (rq > 1024) rq = 1024;
    int32_t frac;
    if (rq <= 64)        frac = 8;                                       // <=1.0x : 0.25/8
    else if (rq <= 128)  frac = 8  + (rq - 64)  * (64  - 8)   / 64;     // 1..2x  : 0.25..2/8
    else if (rq <= 256)  frac = 64 + (rq - 128) * (96  - 64)  / 128;    // 2..4x  : 2..3/8
    else if (rq <= 512)  frac = 96 + (rq - 256) * (128 - 96)  / 256;    // 4..8x  : 3..4/8
    else                 frac = 128 + (rq - 512) * (160 - 128) / 512;   // 8..16x : 4..5/8
    if (frac > 160) frac = 160;
    if (frac < 0) frac = 0;
    return (uint8_t)frac;
}

inline void algo_clahe_apply(uint8_t mode, bool smooth, bool force_reset){
    int w8 = 0;
    if (mode == ALGO_MODE_AUTO) w8 = 2;
    else if (mode == ALGO_MODE_SMOOTH) w8 = 1;
    else if (mode == ALGO_MODE_HDR) w8 = 5;
    g_clahe_weight = (uint8_t)w8;
    if (w8 == 0) return;

    const int clip = (mode == ALGO_MODE_HDR) ? 6 : 4;
    bool reset = force_reset || !g_cl_inited || (mode != g_cl_mode) || !smooth || !g_cl_wt_init;

    for (int tr = 0; tr < 4; tr++) {
        for (int tc = 0; tc < 4; tc++) {
            uint16_t bins[32];
            memset(bins, 0, sizeof(bins));
            int valid = 0;
            int32_t mn = 0, mx = 0;
            int32_t gradSum = 0;
            int32_t gradCnt = 0;
            for (int y = tr * 8; y < tr * 8 + 8; y++) {
                for (int x = tc * 8; x < tc * 8 + 8; x++) {
                    if (!algo_pixel_ok(y, x)) continue;
                    int32_t v = g_twork[y][x];
                    if (valid == 0) { mn = mx = v; }
                    else { if (v < mn) mn = v; if (v > mx) mx = v; }
                    int b = g_q12[y][x] >> 7;
                    if (b > 31) b = 31;
                    bins[b]++;
                    valid++;
                    if (x + 1 < 32 && algo_pixel_ok(y, x + 1)) {
                        int32_t d = g_twork[y][x + 1] - v;
                        gradSum += d >= 0 ? d : -d;
                        gradCnt++;
                    }
                    if (y + 1 < 32 && algo_pixel_ok(y + 1, x)) {
                        int32_t d = g_twork[y + 1][x] - v;
                        gradSum += d >= 0 ? d : -d;
                        gradCnt++;
                    }
                }
            }
            uint16_t target[33];
            target[0] = 0;
            if (valid == 0) {
                // 无有效样本：恒等映射（不会参与混合，权重为 0）
                for (int b = 0; b < 32; b++) target[b + 1] = (uint16_t)((b + 1) * 128);
            } else {
                int excess = 0;
                for (int b = 0; b < 32; b++) {
                    if (bins[b] > clip) { excess += (int)bins[b] - clip; bins[b] = (uint16_t)clip; }
                }
                int remainder = 16;
                int total = 0;
                for (int b = 0; b < 32; b++) {
                    remainder += excess;
                    int add = (int)bins[b] + remainder / 32;
                    remainder %= 32;
                    total += add;
                    if (b < 31) {
                        int t = (int)(((uint32_t)total * 4096u + (uint32_t)valid / 2u) / (uint32_t)valid);
                        if (t > 4096) t = 4096;
                        target[b + 1] = (uint16_t)t;
                    }
                }
                target[32] = 4096;
            }
            uint16_t* lut = g_cl_lut[tr][tc];
            if (reset) {
                memcpy(lut, target, sizeof(target));
            } else {
                for (int b = 0; b < 33; b++) lut[b] = (uint16_t)((lut[b] * 3 + target[b] + 2) / 4);
                lut[0] = 0;
                lut[32] = 4096;
            }
            // 该 tile 的自适应权重（Q8 比例，0..160）
            uint32_t wtTarget = 0;
            if (valid >= 8) {
                int32_t span = mx - mn;
                int32_t gradMean = (gradCnt > 0) ? (gradSum / gradCnt) : 0;
                uint8_t hdrFrac = algo_clahe_snr_weight(span, gradMean);
                wtTarget = (uint32_t)((int)hdrFrac * w8 / 5);
                uint32_t maxWt = (uint32_t)w8 * 32u; // w8/8 * 256
                if (wtTarget > maxWt) wtTarget = maxWt;
            }
            if (reset) g_cl_wt[tr][tc] = (uint8_t)wtTarget;
            else g_cl_wt[tr][tc] = (uint8_t)(((int)g_cl_wt[tr][tc] * 3 + (int)wtTarget + 2) / 4);
        }
    }
    g_cl_inited = true;
    g_cl_wt_init = true;
    g_cl_mode = mode;

    // 空间双线性（tile 中心坐标，权重 0..16）：LUT 与混合权重同时插值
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
            int w00 = (16 - fx) * (16 - fy);
            int w01 = fx * (16 - fy);
            int w10 = (16 - fx) * fy;
            int w11 = fx * fy;
            int wq = (w00 * g_cl_wt[row][col] + w01 * g_cl_wt[row][col + 1]
                    + w10 * g_cl_wt[row + 1][col] + w11 * g_cl_wt[row + 1][col + 1]) >> 8;
            int br = g_q12[y][x];
            int out = br;
            if (wq > 0) {
                int v00 = algo_clahe_eval(g_cl_lut[row][col], br);
                int v01 = algo_clahe_eval(g_cl_lut[row][col + 1], br);
                int v10 = algo_clahe_eval(g_cl_lut[row + 1][col], br);
                int v11 = algo_clahe_eval(g_cl_lut[row + 1][col + 1], br);
                int vt = v00 + ((v01 - v00) * fx) / 16;
                int vb = v10 + ((v11 - v10) * fx) / 16;
                int local = vt + ((vb - vt) * fy) / 16;
                out = (br * (256 - wq) + local * wq + 128) >> 8;
            }
            if (out < 0) out = 0;
            if (out > 4095) out = 4095;
            g_q12[y][x] = (uint16_t)out;
        }
    }
}

// ---------------------------------------------------------------------------
// 视觉 pass（空间 + 动态范围 + CLAHE），advance=false 时不推进任何时域状态
// ---------------------------------------------------------------------------
inline void algo_visual_pass(const ThermalFrame* f, uint8_t mode, bool advance, uint32_t dt, bool nuc_on){
    algo_spatial_detail(f, mode, nuc_on);
    bool rngReset = false;
    algo_update_dynamic_range(mode, dt, advance, &rngReset);
    algo_clahe_apply(mode, advance, rngReset || (dt > 750) || !advance);
}

// 完整处理一幅真实新帧（推进噪声/时域/NUC/动态范围/CLAHE 全部状态）
inline void algo_process_frame(const ThermalFrame* f, uint8_t mode, bool nuc_on){
    algo_init_tables();
    for (int y = 0; y < 32; y++) g_invalid[y] = f->clippedCols[y];

    if (!g_tflt_ok) {
        for (int y = 0; y < 32; y++) {
            g_prevInvalid[y] = g_invalid[y];
            for (int x = 0; x < 32; x++) {
                g_tflt[y][x] = f->q8[y][x];
                g_prevRaw[y][x] = f->q8[y][x];
            }
        }
        g_tflt_ok = true;
        g_noiseQ8 = 512;
        g_motionPixels = 0;
        g_prevMs = f->ms;
        g_prevSeq = f->seq;
        algo_compute_residual_map(f, g_resPrev);   // v6.5: 首帧残差图作为下一帧运动连续性参考
        memset(g_resPrev2, 0, sizeof(g_resPrev2));
        memset(g_resPrev3, 0, sizeof(g_resPrev3));
        memset(g_motionFastMask, 0, sizeof(g_motionFastMask));
        g_motionFastPixels = 0;
        g_shiftX = 0; g_shiftY = 0; g_shiftConf = 0; g_shiftValid = false;
        algo_visual_pass(f, mode, true, 0, nuc_on);
        return;
    }

    uint32_t dt = (uint32_t)(f->ms - g_prevMs);
    algo_update_local_activity(f);              // 局部场景活动（用上一帧原始数据）
    algo_update_noise_estimate(f);              // 用上一帧原始数据估计噪声（排除无效像元）
    algo_compute_residual_map(f, g_resCur);     // v6.5: 当前帧空间残差图（空间联合运动检测）
    algo_temporal_update(f, mode, dt);          // 更新 tflt 历史（含运动检测快速跟随）
    for (int y = 0; y < 32; y++) {
        g_prevInvalid[y] = g_invalid[y];
        for (int x = 0; x < 32; x++) {
            g_prevRaw[y][x] = f->q8[y][x];
            g_resPrev3[y][x] = g_resPrev2[y][x]; // 残差历史后移：prev2 -> prev3
            g_resPrev2[y][x] = g_resPrev[y][x];  // prev -> prev2
            g_resPrev[y][x] = g_resCur[y][x];
        }
    }
    algo_nuc_learn(mode, nuc_on);               // NUC 只由 tflt 学习，不回写 tflt
    g_prevMs = f->ms;
    g_prevSeq = f->seq;
    algo_visual_pass(f, mode, true, dt, nuc_on);
}

// 不推进时域历史，仅用当前保留的历史/暂停帧重新计算视觉场（暂停时切换模式/NUC 用）
inline void algo_recompute_visual(const ThermalFrame* f, uint8_t mode, bool nuc_on){
    algo_init_tables();
    for (int y = 0; y < 32; y++) g_invalid[y] = f->clippedCols[y];
    if (!g_tflt_ok) {
        for (int y = 0; y < 32; y++) {
            g_prevInvalid[y] = g_invalid[y];
            for (int x = 0; x < 32; x++) {
                g_tflt[y][x] = f->q8[y][x];
                g_prevRaw[y][x] = f->q8[y][x];
            }
        }
        g_tflt_ok = true;
        algo_compute_residual_map(f, g_resPrev);
    }
    algo_visual_pass(f, mode, false, 0, nuc_on); // nuc_on 必须生效（v6.3 问题 1）
}

// ---------------------------------------------------------------------------
// 7) EDGE PRO：方向自适应保边重建（第四种插值模式 mode=3）
//    在 32x32 亮度场上预计算四个方向梯度与置信度，输出阶段复用
// ---------------------------------------------------------------------------
inline uint8_t algo_edge_pro_dir(const uint16_t src[32][32], int y, int x, uint8_t* outConf){
    int xm = x > 0 ? x - 1 : 0, xp = x < 31 ? x + 1 : 31;
    int ym = y > 0 ? y - 1 : 0, yp = y < 31 ? y + 1 : 31;
    // 孤立热点/冷点（中心为 3x3 严格极值且与邻域差异明显）：保留峰值与局部形状，
    // 不启用方向插值，回退现有 EDGE+（其 2x2 极值钳制可保持单像元峰）
    int32_t cc = src[y][x];
    int32_t nmax = 0, nmin = 65535;
    for (int dy = -1; dy <= 1; dy++) {
        int yy = y + dy;
        if (yy < 0 || yy > 31) continue;
        for (int dx = -1; dx <= 1; dx++) {
            if (dy == 0 && dx == 0) continue;
            int xx = x + dx;
            if (xx < 0 || xx > 31) continue;
            int32_t v = src[yy][xx];
            if (v > nmax) nmax = v;
            if (v < nmin) nmin = v;
        }
    }
    if (cc > nmax && cc - nmax >= 32) { *outConf = 0; return 0; }
    if (cc < nmin && nmin - cc >= 32) { *outConf = 0; return 0; }
    int32_t gh  = src[y][xp]  - src[y][xm];  if (gh  < 0) gh  = -gh;
    int32_t gv  = src[yp][x]  - src[ym][x];  if (gv  < 0) gv  = -gv;
    int32_t gd1 = src[yp][xp] - src[ym][xm]; if (gd1 < 0) gd1 = -gd1;
    int32_t gd2 = src[yp][xm] - src[ym][xp]; if (gd2 < 0) gd2 = -gd2;
    int32_t g[4] = {gh, gv, gd1, gd2};
    int32_t con = 0;
    for (int i = 0; i < 4; i++) if (g[i] > con) con = g[i];
    int m1 = 0, m2 = 1;
    if (g[m2] < g[m1]) { int t = m1; m1 = m2; m2 = t; }
    for (int i = 2; i < 4; i++) {
        if (g[i] < g[m1]) { m2 = m1; m1 = i; }
        else if (g[i] < g[m2]) { m2 = i; }
    }
    int32_t g1 = g[m1], g2 = g[m2];
    *outConf = 0;
    if (g2 <= g1 || con < 32) return 0;          // 平坦区域或方向不明确：回退 EDGE+
    int32_t ratio = ((g2 - g1) * 256) / (g2 + 32); // 0..~256 方向对比度
    int32_t strength = (con >= 128) ? 256 : con * 2; // 弱边缘降低置信度
    int32_t conf = (ratio * strength) >> 8;
    if (conf > 255) conf = 255;
    if (conf < 8) return 0;
    *outConf = (uint8_t)conf;
    return (uint8_t)(m1 + 1); // 1=H(水平边,沿x插值) 2=V(垂直边,沿y插值) 3=D45(沿(1,1)) 4=D135(沿(1,-1))
}

inline void algo_build_edge_pro(const uint16_t src[32][32]){
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++) {
            uint8_t conf = 0;
            uint8_t dir = algo_edge_pro_dir(src, y, x, &conf);
            g_dir[y][x] = dir;
            g_dirConf[y][x] = conf;
        }
    g_dir_ready = true;
}

// 沿指定边缘方向在源坐标 (fxq, fyq)（Q8，0..31*256）处取值
inline int32_t algo_edge_pro_sample(const uint16_t src[32][32], uint8_t dir, int32_t fxq, int32_t fyq){
    int32_t v;
    if (dir == 1) {            // 水平边：在最近源行上沿 x 线性插值
        int row = (fyq + 128) >> 8;
        if (row > 31) row = 31;
        int ix = fxq >> 8;
        if (ix > 30) ix = 30;
        int t = fxq - (ix << 8);
        if (t > 256) t = 256;
        v = ((int32_t)src[row][ix] * (256 - t) + (int32_t)src[row][ix + 1] * t + 128) >> 8;
    } else if (dir == 2) {     // 垂直边：在最近源列上沿 y 线性插值
        int col = (fxq + 128) >> 8;
        if (col > 31) col = 31;
        int iy = fyq >> 8;
        if (iy > 30) iy = 30;
        int t = fyq - (iy << 8);
        if (t > 256) t = 256;
        v = ((int32_t)src[iy][col] * (256 - t) + (int32_t)src[iy + 1][col] * t + 128) >> 8;
    } else if (dir == 3) {     // 45° 边（沿 (1,1)）：y - x = k
        int k = (fyq - fxq + 128) >> 8;
        int i0 = fxq >> 8;
        if (i0 > 30) i0 = 30;
        int t = fxq - (i0 << 8);
        if (t > 256) t = 256;
        int x0 = i0, x1 = i0 + 1;
        int y0 = i0 + k, y1 = i0 + 1 + k;
        if (y0 < 0) y0 = 0;
        if (y0 > 31) y0 = 31;
        if (y1 < 0) y1 = 0;
        if (y1 > 31) y1 = 31;
        v = ((int32_t)src[y0][x0] * (256 - t) + (int32_t)src[y1][x1] * t + 128) >> 8;
    } else {                   // 135° 边（沿 (1,-1)）：y + x = k
        int k = (fyq + fxq + 128) >> 8;
        int i0 = fxq >> 8;
        if (i0 > 30) i0 = 30;
        int t = fxq - (i0 << 8);
        if (t > 256) t = 256;
        int x0 = i0, x1 = i0 + 1;
        int y0 = k - i0, y1 = k - i0 - 1;
        if (y0 < 0) y0 = 0;
        if (y0 > 31) y0 = 31;
        if (y1 < 0) y1 = 0;
        if (y1 > 31) y1 = 31;
        v = ((int32_t)src[y0][x0] * (256 - t) + (int32_t)src[y1][x1] * t + 128) >> 8;
    }
    if (v < 0) v = 0;
    if (v > 4095) v = 4095;
    return v;
}

// ---------------------------------------------------------------------------
// 8) 可分离双三次 / EDGE+ / EDGE PRO / NEAREST 渲染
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

// mode: 0=NEAREST 1=BICUBIC 2=EDGE+ 3=EDGE PRO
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
    if (mode > 3) mode = 2;
    bool edge = (mode == 2);
    bool edgePro = (mode == 3);
    if (edgePro) algo_build_edge_pro(src);
    g_pair_r0 = g_pair_r1 = -1;
    for (int dy = 0; dy < VIEW_H; dy++) {
        int pv = VIEW_H - 1 - dy;
        const uint8_t* ri = g_tbl_idx[pv];
        const int16_t* rw = g_tbl_w[pv];
        int32_t* r0 = algo_hrow_get(ri[0], src);
        int32_t* r1 = algo_hrow_get(ri[1], src);
        int32_t* r2 = algo_hrow_get(ri[2], src);
        int32_t* r3 = algo_hrow_get(ri[3], src);
        if ((edge || edgePro) && (g_pair_r0 != (int16_t)ri[1] || g_pair_r1 != (int16_t)ri[2])) {
            g_pair_r0 = (int16_t)ri[1]; g_pair_r1 = (int16_t)ri[2];
            const uint16_t* sa = src[ri[1]];
            const uint16_t* sb = src[ri[2]];
            for (int c = 0; c < 32; c++) {
                uint16_t a = sa[c], b = sb[c];
                g_colmin[c] = (a < b) ? a : b;
                g_colmax[c] = (a > b) ? a : b;
            }
        }
        int32_t fyq = g_pos_q8[pv];
        int sy = (fyq + 128) >> 8;
        if (sy > 31) sy = 31;
        uint16_t* out = dst + dy * VIEW_W;
        for (int x = 0; x < VIEW_W; x++) {
            int32_t s = r0[x] * (int32_t)rw[0] + r1[x] * (int32_t)rw[1]
                      + r2[x] * (int32_t)rw[2] + r3[x] * (int32_t)rw[3];
            int32_t v = (s + 32768) >> 16;
            if (edge || edgePro) {
                int c0 = g_tbl_idx[x][1], c1 = g_tbl_idx[x][2];
                int mn = g_colmin[c0] < g_colmin[c1] ? g_colmin[c0] : g_colmin[c1];
                int mx = g_colmax[c0] > g_colmax[c1] ? g_colmax[c0] : g_colmax[c1];
                if (v < mn) v = mn;
                if (v > mx) v = mx;
            }
            if (edgePro) {
                int fxq = g_pos_q8[x];
                int sx = (fxq + 128) >> 8;
                if (sx > 31) sx = 31;
                uint8_t d = g_dir[sy][sx];
                uint8_t c = g_dirConf[sy][sx];
                if (d && c) {
                    int32_t ve = algo_edge_pro_sample(src, d, fxq, fyq);
                    v = (ve * (int32_t)c + v * (int32_t)(256 - c) + 128) >> 8;
                }
            }
            if (v < 0) v = 0;
            if (v > 4095) v = 4095;
            out[x] = palette[(v * 180) >> 12];
        }
    }
    // 下一帧复用行缓存前使槽位失效（源内容可能改变）
    for (int i = 0; i < 4; i++) g_hslot[i] = -1;
}

#endif // THERMAL_ALGO_H
