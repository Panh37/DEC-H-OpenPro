// ============================================================================
// comm_bus.h — v6.3 双核通信基础：完整帧三缓冲、UI 命令邮箱、UI 状态快照、诊断变量
// 纯 C/C++ 类型，不依赖 Arduino（主机测试可直接编译）。
// ============================================================================
#ifndef COMM_BUS_H
#define COMM_BUS_H

#include <stdint.h>
#include <string.h>
#include <stdbool.h>

// ---------------------------------------------------------------------------
// 短临界区锁
// 固件：直接使用 RP2040 硬件 spinlock #20（不需运行时初始化，双核启动早期即可用）。
// 主机测试：std::mutex。注意该锁不可重入，临界区内不得再调用加锁函数。
// ---------------------------------------------------------------------------
#ifdef HOST_SIM
// 主机模拟：GCC 原子自旋锁（不依赖 std::mutex/线程库）
struct CommLock {
    static volatile int& flag(){ static volatile int f = 0; return f; }
    CommLock(){ while (__sync_lock_test_and_set((int*)&flag(), 1)) { /* spin */ } }
    ~CommLock(){ __sync_lock_release((int*)&flag()); }
};
#else
#include "hardware/sync.h"
#define COMM_SPINLOCK_NUM 20
struct CommLock {
    uint32_t save;
    CommLock(){ save = spin_lock_blocking(spin_lock_instance(COMM_SPINLOCK_NUM)); }
    ~CommLock(){ spin_unlock(spin_lock_instance(COMM_SPINLOCK_NUM), save); }
};
#endif

// ---------------------------------------------------------------------------
// 完整测量帧（真实测温链的输出，视觉链只读副本）
// 大小约 4252 字节。
// ---------------------------------------------------------------------------
struct ThermalFrame {
    int32_t q8[32][32];        // Q8 温度（0.1K*256）：Q8 = Kelvin*2560，0°C = 699264
    int32_t low, high, mean;   // 统计区(3..29 x 3..29) 最低/最高/平均 Q8
    uint32_t seq;              // 帧序号（从 1 递增）
    uint32_t ms;               // 采集时间戳 millis
    uint32_t clippedCols[32];  // 逐行 32bit 位图：1=该像元超出有效温度表范围/不可信
    uint16_t clipped;          // 超范围/不可信像元总数
    uint8_t peakRow, peakCol;  // 统计区最高温像素位置
    uint8_t calibrated;        // 1=标定表号匹配且 Ta 在查找表范围内，可显示绝对温度
    uint8_t calReason;         // bit0=表号不匹配 bit1=Ta 超范围
    uint8_t roiClipped;        // 1=统计区包含不可信像元（MAX/MIN/AVG 不可用）
    uint8_t reserved;
};

// 单像元有效性：bit=1 表示不可信
inline bool frame_pixel_valid(const ThermalFrame* f, int y, int x){
    return ((f->clippedCols[y] >> x) & 1u) == 0;
}
// 中心统计区(MAX/MIN/AVG/自动追踪)是否可信
inline bool frame_stats_valid(const ThermalFrame* f){
    return f->calibrated && f->roiClipped == 0;
}
// 完整帧是否可作为 HTA1 正常测温帧输出（不允许任何不可信像元）
inline bool frame_hta_valid(const ThermalFrame* f){
    return f->calibrated && f->clipped == 0;
}

// ---------------------------------------------------------------------------
// 三缓冲：writing（核心0写入）/ pending（已发布待取）/ view（核心1当前显示）
// latest 指向最近一次发布的完整帧（核心0串口读取用）
// ---------------------------------------------------------------------------
inline ThermalFrame g_frames[3];
inline ThermalFrame* g_fb_writing = &g_frames[0];
inline ThermalFrame* g_fb_pending = &g_frames[1];
inline ThermalFrame* g_fb_view    = &g_frames[2];
inline ThermalFrame* g_fb_latest  = nullptr;
inline volatile bool g_fb_has_new = false;
inline uint32_t g_fb_next_seq = 0;
inline uint32_t g_fb_pub_seq  = 0;
inline uint32_t g_fb_replaced = 0;
inline bool     g_fb_inited   = false;

inline void frame_bus_init(){
    CommLock lk;
    if (g_fb_inited) return;
    memset(g_frames, 0, sizeof(g_frames));
    g_fb_writing = &g_frames[0];
    g_fb_pending = &g_frames[1];
    g_fb_view    = &g_frames[2];
    g_fb_latest  = nullptr;
    g_fb_has_new = false;
    g_fb_next_seq = 0;
    g_fb_pub_seq  = 0;
    g_fb_replaced = 0;
    g_fb_inited = true;
}

// 核心0：完成一帧计算后调用。函数内部填 seq/ms，并在极短临界区交换指针。
// 返回值：是否覆盖了尚未被消费的 pending 帧。
inline bool frame_bus_publish(uint32_t now_ms, ThermalFrame** outLatest){
    bool hadUnconsumed;
    CommLock lk;
    g_fb_next_seq++;
    g_fb_writing->seq = g_fb_next_seq;
    g_fb_writing->ms  = now_ms;
    hadUnconsumed = g_fb_has_new;
    if (hadUnconsumed) g_fb_replaced++;
    ThermalFrame* t = g_fb_writing; g_fb_writing = g_fb_pending; g_fb_pending = t;
    g_fb_has_new = true;
    g_fb_latest  = g_fb_pending;
    g_fb_pub_seq = g_fb_next_seq;
    if (outLatest) *outLatest = g_fb_latest;
    return hadUnconsumed;
}

// 核心1：尝试取走最新 pending 帧作为 view。仅当有新帧时返回 true。
inline bool frame_bus_take(ThermalFrame** viewOut){
    bool got = false;
    CommLock lk;
    if (g_fb_has_new) {
        ThermalFrame* t = g_fb_view; g_fb_view = g_fb_pending; g_fb_pending = t;
        g_fb_has_new = false;
        got = true;
    }
    *viewOut = g_fb_view;
    return got;
}

inline ThermalFrame* frame_bus_latest(){ CommLock lk; return g_fb_latest; }
inline uint32_t frame_bus_pub_seq(){ CommLock lk; return g_fb_pub_seq; }
inline uint32_t frame_bus_replaced(){ CommLock lk; return g_fb_replaced; }
inline uint32_t frame_bus_next_seq(){ CommLock lk; return g_fb_next_seq; }

// 核心0写帧缓冲快捷函数：返回当前私有 writing 缓冲（仅核心0调用）
inline ThermalFrame* frame_bus_writing(){ return g_fb_writing; }

// ---------------------------------------------------------------------------
// UI 命令邮箱：核心0解析串口命令 -> 投递命令 -> 核心1执行并发布状态 -> 核心0响应
// ---------------------------------------------------------------------------
enum UiCmdType : uint8_t {
    UI_CMD_NONE = 0,
    UI_CMD_SET_INTERP,     // arg: 0..2，<0 表示循环下一个
    UI_CMD_SET_CMAP,       // arg: >=0 绝对索引；-1 下一个；-2 上一个
    UI_CMD_SET_BRIGHT,     // arg: 亮度 5..255
    UI_CMD_TOGGLE_UNIT,    // 摄氏/华氏切换
    UI_CMD_SET_IMAGE,      // arg: 0..3，<0 表示循环下一个
    UI_CMD_TOGGLE_NUC,     // NUC 开关
    UI_CMD_NUC_RESET       // 清零 NUC 偏置
};

struct UiCommandBox {
    uint8_t  type;
    int16_t  arg;
    volatile uint8_t  pending;
    uint8_t  pad;
    volatile uint32_t seq;
    volatile uint32_t doneSeq;
};
inline UiCommandBox g_ui_cmd = {UI_CMD_NONE, 0, 0, 0, 0, 0};

inline uint32_t ui_cmd_post(uint8_t type, int16_t arg){
    uint32_t seq;
    {
        CommLock lk;
        seq = g_ui_cmd.seq + 1;
        g_ui_cmd.seq = seq;
        g_ui_cmd.type = type;
        g_ui_cmd.arg = arg;
        g_ui_cmd.pending = 1;
    }
    return seq;
}
inline bool ui_cmd_busy(){ CommLock lk; return g_ui_cmd.pending != 0; }
inline uint32_t ui_cmd_last_seq(){ CommLock lk; return g_ui_cmd.seq; }
inline uint32_t ui_cmd_done_seq(){ CommLock lk; return g_ui_cmd.doneSeq; }
// 核心1：查看待执行命令（不清除 pending，执行并发布状态后再调用 ui_cmd_finish）
inline bool ui_cmd_peek(uint8_t* type, int16_t* arg, uint32_t* seq){
    CommLock lk;
    if (!g_ui_cmd.pending) return false;
    *type = g_ui_cmd.type;
    *arg  = g_ui_cmd.arg;
    *seq  = g_ui_cmd.seq;
    return true;
}
inline void ui_cmd_finish(uint32_t seq){
    CommLock lk;
    g_ui_cmd.doneSeq = seq;
    g_ui_cmd.pending = 0;
}

// ---------------------------------------------------------------------------
// UI 状态快照（核心1发布，核心0读取）
// ---------------------------------------------------------------------------
struct UiStatus {
    uint32_t magic;
    float    bat_v;
    uint8_t  bat_pct;
    uint8_t  brightness;
    uint8_t  interp_mode;
    uint8_t  cmap;
    uint8_t  image_mode;
    uint8_t  fahrenheit;
    uint8_t  nuc_on;
    uint8_t  clahe_on;
    uint8_t  paused;
    uint8_t  cursor_mode;
    uint8_t  touch_ok;
    uint8_t  streaming;
    uint8_t  pad[2];
    uint32_t shown_seq;
    uint32_t shown_ms;
    uint32_t draws;
    uint32_t render_us;
    int32_t  noiseQ8;
};
inline UiStatus g_ui_status;

inline void ui_status_publish(const UiStatus& s){
    CommLock lk;
    g_ui_status = s;
}
inline UiStatus ui_status_snapshot(){
    CommLock lk;
    return g_ui_status;
}

// ---------------------------------------------------------------------------
// 诊断变量（核心0采集/启动流程更新，核心1心跳更新，串口 d 读取）
// ---------------------------------------------------------------------------
inline volatile uint8_t  diag_boot_stage = 0;      // 1=上电 3=探测 4=读EEPROM 5=配置TRIM 6=预热 7=就绪
inline volatile uint32_t diag_boot_t0 = 0;
inline volatile uint32_t diag_boot_probe_tries = 0;
inline volatile uint32_t diag_boot_ms_probe = 0;
inline volatile uint32_t diag_boot_ms_eeprom = 0;
inline volatile uint32_t diag_boot_ms_config = 0;
inline volatile uint32_t diag_boot_ms_ready = 0;
inline volatile uint8_t  diag_boot_warm = 0;
inline volatile uint8_t  diag_boot_retry = 0;       // 当前重试次数
inline volatile uint8_t  diag_boot_retry_kind = 0;  // 1=CAL 2=TRIM 3=PROBE
inline volatile bool     diag_sensor_ok = false;    // EEPROM 标定读取成功
inline volatile uint32_t diag_sensor_id = 0;
inline volatile uint16_t diag_sensor_tbl = 0;
inline volatile bool     diag_table_match = false;  // 表号是否等于期望 TABLENUMBER
inline volatile uint8_t  diag_cal_reason = 0;
inline volatile uint8_t  diag_mbit = 0;
inline volatile uint8_t  diag_clk = 0;
inline volatile bool     diag_touch_ok = false;
inline volatile uint32_t diag_cal_err = 0;          // 标定读取失败次数（累计，v6.5 改为 uint32 不回绕）
inline volatile uint32_t diag_trim_err = 0;         // TRIM 配置失败次数（累计）
inline volatile uint32_t diag_read_err = 0;         // 传感器采集错误次数（累计）
inline volatile uint32_t diag_calc_us = 0;          // 最近一次温度计算耗时
inline volatile uint8_t  diag_status = 0;           // 最近传感器状态寄存器
inline volatile uint16_t diag_Ta = 0;               // 环境温度 0.1K
inline volatile uint16_t diag_ptat = 0;
inline volatile uint16_t diag_vdd = 0;
inline volatile uint16_t diag_clipped = 0;
inline volatile bool     diag_frame_valid = false;
inline volatile bool     diag_sensor_degraded = false; // v6.5: 预热超时仍未获得有效帧（降级运行）
inline volatile uint32_t diag_dt_ms = 0;
inline volatile uint32_t diag_fps_x10 = 0;
inline volatile uint32_t flag_sensor_ok = 0;

// 探头启动状态码
enum {
    PROB_CONNECTING = 0,
    PROB_INITIALIZING,
    PROB_PREPARING,
    PROB_READY,
    PROB_DEGRADED
};
inline uint8_t prob_status = PROB_CONNECTING;

// 核心1 心跳
inline volatile uint32_t diag_hb_ms = 0;
inline volatile uint8_t  diag_stage = 0;
inline volatile uint32_t diag_loops = 0;
inline volatile uint32_t diag_reboots = 0;
inline volatile uint8_t  diag_last_stall_stage = 0;
inline volatile uint32_t diag_last_stall_loops = 0;

// ---------------------------------------------------------------------------
// 小工具
// ---------------------------------------------------------------------------
// 核心1看门狗判定：先取心跳快照再取 now（避免跨核刷新造成下溢误重启）
inline bool wdt_should_reboot(uint32_t hb_snapshot, uint32_t now_ms, uint32_t loops, bool sensor_ok, uint32_t limit_ms = 8000){
    if (!sensor_ok || loops == 0) return false;
    return (uint32_t)(now_ms - hb_snapshot) > limit_ms;
}
// 测量帧年龄是否仍在可信期内（1500ms）
inline bool frame_age_valid(uint32_t now_ms, uint32_t frame_ms, uint32_t max_age_ms = 1500){
    return (uint32_t)(now_ms - frame_ms) <= max_age_ms;
}
// 通用截止时间判定（OSD 到期、退避等待等），处理 32 位回绕
inline bool deadline_active(uint32_t now_ms, uint32_t until_ms){
    return (int32_t)(now_ms - until_ms) < 0;
}
// 对称舍入除法：num/den 四舍五入，正负对称（den>0）
inline int32_t div_round_sym(int32_t num, int32_t den){
    if (num >= 0) return (num + den / 2) / den;
    return -(((-num) + den / 2) / den);
}

#endif // COMM_BUS_H
