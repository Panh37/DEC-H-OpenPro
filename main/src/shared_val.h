#ifndef SHARED_VAL_H
#define SHARED_VAL_H

#include <Arduino.h>
#include <string.h>
#include "comm_bus.h"

#define DEC_H_VERSION "v6.5"
#define BOOT_WARM_FRAMES 2      // 开机预热 = 2 幅真正完成 BLIND/PTAT/VDD 并可发布的完整温度帧

// 横屏界面布局（rotation 1：280 x 240）
// 热图 240x240 水平居中（x=20..259, y=0..239）；右侧 20px 极窄栏（x=260..279）
// 注意：实机屏幕圆角 >20px，四角仍可能被玻璃轻微遮挡（项目长期备忘记录）。
#define UI_IMG_X   20
#define UI_IMG_Y   0
#define UI_IMG_W   240
#define UI_IMG_H   240
#define UI_INFO_X  260
#define INFO_STRIP_Y 72
#define INFO_STRIP_W 20
#define INFO_STRIP_H 108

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


// ================= UI 状态（全部由核心1读写） =================
int brightness = 255;
uint16_t test_point[2] = {UI_IMG_X + UI_IMG_W / 2, UI_IMG_Y + UI_IMG_H / 2}; // 固定光标屏幕坐标
uint8_t interp_mode = 2;  // 插值算法：0=NEAREST 1=BICUBIC 2=EDGE+（默认） 3=EDGE PRO
bool flag_in_photo_mode = false;  // 是否正处于暂停模式(画面冻结)
bool flag_fahrenheit = false;     // 华氏度显示开关
bool flag_streaming = false;      // 串口连续图传开关（仅核心0使用）
bool flag_show_cursor = true;     // 是否显示温度采集指针
bool flag_clear_cursor = false;   // 暂停状态下请求重绘
uint8_t cursor_mode = 1;          // down 短按切换：0=固定选点 1=自动追踪最高温 2=隐藏
uint8_t cmap_now_choose = COLORMAP_TURBO;
uint8_t image_mode = 1;           // 图像增强模式：0=STANDARD 1=AUTO GAIN 2=SMOOTH 3=HDR
bool flag_use_nuc = true;         // 软件 NUC 开关
bool flag_use_kalman = false;     // 历史保留变量
bool flag_trace_max = false;      // 历史保留变量
uint8_t vbat_percent = 100;

// ================= UI 重绘请求位（核心1 内部使用） =================
#define UI_REDRAW_FULL    0x01   // 重取测量帧并全部重绘
#define UI_REDRAW_VISUAL  0x02   // 不推进时域历史，重算视觉场并重绘
#define UI_REDRAW_RENDER  0x04   // 仅从当前 Q12 场重新插值/着色（插值/伪彩改变）
#define UI_REDRAW_INFO    0x08   // 仅刷新右侧信息栏（电池等）
volatile uint8_t ui_redraw_bits = 0;
inline void ui_request_redraw(uint8_t bits){ ui_redraw_bits |= bits; }

inline const char* interp_mode_name(uint8_t m){
    static const char* names[] = {"NEAREST", "BICUBIC", "EDGE+", "EDGE PRO"};
    if (m > 3) return "?";
    return names[m];
}

inline const char* image_mode_name(uint8_t m){
    static const char* names[] = {"IMAGE: STANDARD", "IMAGE: AUTO GAIN", "IMAGE: SMOOTH", "IMAGE: HDR"};
    if (m > 3) return "?";
    return names[m];
}

// 屏幕提示信息（OSD）：切换插值/伪彩/单位等时在热图上方短暂显示（核心1）
char osd_text[24] = "";
unsigned long osd_until_ms = 0;
uint16_t osd_color = 0xFFFF;

inline void osd_show(const char* msg, uint16_t color = 0xFFFF, uint32_t duration_ms = 1800){
    strncpy(osd_text, msg, sizeof(osd_text) - 1);
    osd_text[sizeof(osd_text) - 1] = 0;
    osd_color = color;
    osd_until_ms = millis() + duration_ms;
}

#endif
