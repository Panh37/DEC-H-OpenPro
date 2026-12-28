#ifndef SHARED_VAL_H
#define SHARED_VAL_H

#include <Arduino.h>
#include <string.h>

#define DEC_H_VERSION "v6.2"
#define BOOT_WARM_FRAMES 16   // 开机预热帧数（原 55）

// 横屏界面布局（rotation 1：280 x 240）
// 热图 240x240 水平居中（x=20..259, y=0..239）：离左右圆角各留 20px，完全无裁切；
// 右侧 20px 极窄栏（x=260..279）用 3x5 点阵小字体显示 MAX/MIN/AVG/BAT/电压
#define UI_IMG_X   20
#define UI_IMG_Y   0
#define UI_IMG_W   240
#define UI_IMG_H   240
#define UI_INFO_X  260

enum  {
    COLORMAP_CLASSIC,
    COLORMAP_TURBO,
    COLORMAP_HOT,
    COLORMAP_VIRIDIS,
    COLORMAP_INFERNO,
    COLORMAP_GRAYSR, // 白热
    COLORMAP_IRONBOW,// 铁红（亮度单调）
    COLORMAP_ARCTIC, // 冰蓝（亮度单调）
    COLORMAP_GRAYS   // 黑热
}; // 颜色映射表类型

inline const char* colormap_name(uint8_t i){
    static const char* names[] = {"CLASSIC", "TURBO", "HOT", "VIRIDIS", "INFERNO", "WHITE HOT", "IRONBOW", "ARCTIC", "BLACK HOT"};
    if (i > COLORMAP_GRAYS) return "?";
    return names[i];
}

enum  {
    PROB_CONNECTING,
    PROB_INITIALIZING,
    PROB_PREPARING,
    PROB_READY
}; // 探头目前的启动状态码

// 线程锁
bool prob_lock = true;
bool pix_cp_lock = false;
bool flag_sensor_ok = false;
bool cmap_loading_lock = false; // 颜色映射表加载锁
// 共享变量
int brightness = 255;
unsigned short T_max, T_min;// 温度
unsigned long  T_avg; // 温度平均值

uint16_t test_point[2] = {UI_IMG_X + UI_IMG_W / 2, UI_IMG_Y + UI_IMG_H / 2};  // 测温点的位置
bool flag_use_kalman = false;  // 保留变量
uint8_t interp_mode = 2;  // 插值算法：0=NEAREST 1=BICUBIC 2=EDGE+（默认）
bool flag_trace_max = false;  // 保留变量
bool flag_in_photo_mode = false;  // 是否正处于照相模式(画面暂停)
bool flag_fahrenheit = false;  // 华氏度显示开关
bool flag_streaming = false;  // 串口图传开关
bool flag_show_cursor = true; // 是否显示温度采集指针
bool flag_clear_cursor = false; // 是否拍照模式下清除温度采集指针
uint8_t cursor_mode = 1;  // 默认开机自动追踪最高温（down 短按切换：0=固定选点 1=追踪最高温 2=隐藏）
uint8_t cmap_now_choose = COLORMAP_TURBO;  // 当前所使用的颜色映射表
uint8_t image_mode = 1;  // 图像增强模式：0=STANDARD 1=AUTO GAIN 2=SMOOTH 3=HDR
bool flag_use_nuc = true;  // 无快门固定图案噪声校正（NUC）开关

inline const char* interp_mode_name(uint8_t m){
    static const char* names[] = {"NEAREST", "BICUBIC", "EDGE+"};
    if (m > 2) return "?";
    return names[m];
}

inline const char* image_mode_name(uint8_t m){
    static const char* names[] = {"IMAGE: STANDARD", "IMAGE: AUTO GAIN", "IMAGE: SMOOTH", "IMAGE: HDR"};
    if (m > 3) return "?";
    return names[m];
}
uint8_t vbat_percent = 100;  // 电池电量百分比
uint8_t prob_status = PROB_CONNECTING;  // 探头当前状态

// 运行诊断：核心1心跳 + 当前执行阶段，用于死机定位（核心0 串口 d 命令读取）
volatile uint32_t diag_hb_ms = 0;     // 核心1 最后一次心跳时间
volatile uint8_t  diag_stage = 0;     // 核心1 当前所在阶段
volatile uint32_t diag_loops = 0;     // 核心1 主循环计数
volatile uint32_t diag_reboots = 0;   // 看门狗触发重启次数
volatile uint8_t  diag_last_stall_stage = 0;    // 上一次核心1卡死时的阶段
volatile uint32_t diag_last_stall_loops = 0;    // 上一次核心1卡死时的循环计数
volatile bool     diag_sensor_ok = false;       // 探头通信/EEPROM 校准数据是否读取成功
volatile uint32_t diag_sensor_id = 0;           // 探头 EEPROM 中的 32 位 ID
volatile uint16_t diag_sensor_tbl = 0;          // 探头温度表编号
volatile bool     diag_touch_ok = false;        // 触摸芯片 I2C ACK 探测结果
// 开机流程实时阶段（核心0更新，核心1据此边等边打印真实进度）
volatile uint8_t  diag_boot_stage = 0;          // 1=上电延时 3=探测探头 4=读EEPROM 5=配置探头 6=预热采样 7=就绪
volatile uint32_t diag_boot_t0 = 0;             // 开机起始毫秒
volatile uint32_t diag_boot_probe_tries = 0;    // I2C 探测尝试次数
volatile uint32_t diag_boot_ms_probe = 0;       // 探测成功耗时(ms)
volatile uint32_t diag_boot_ms_eeprom = 0;      // 读校准 EEPROM 耗时(ms)
volatile uint32_t diag_boot_ms_config = 0;      // 配置传感器耗时(ms)
volatile uint32_t diag_boot_ms_ready = 0;       // 就绪总耗时(ms)
volatile uint8_t  diag_boot_warm = 0;           // 预热采样帧数(0..55)

// 屏幕提示信息（OSD）：切换插值/伪彩/单位等时在热图上方短暂显示
char osd_text[24] = "";
unsigned long osd_until_ms = 0;
uint16_t osd_color = 0xFFFF;

inline void osd_show(const char* msg, uint16_t color = 0xFFFF){
    strncpy(osd_text, msg, sizeof(osd_text) - 1);
    osd_text[sizeof(osd_text) - 1] = 0;
    osd_color = color;
    osd_until_ms = millis() + 1800;
}

#endif
