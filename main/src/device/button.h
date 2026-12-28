#ifndef BUTTON_H
#define BUTTON_H

#include <Arduino.h>
#include "../shared_val.h"
#include "../colormap.h"
#define BTN_LONG_PUSH_T 1000
#define BUTTON_PIN 24
#define BUTTON_TRIG_LEVEL LOW

// 拍摄键短按：暂停 / 恢复实时画面
void func_button_pushed(){
    flag_in_photo_mode = !flag_in_photo_mode;
    ui_request_redraw(UI_REDRAW_FULL);
}

// 拍摄键长按：NEAREST -> BICUBIC -> EDGE+ -> EDGE PRO 循环
void func_button_long_pushed(){
    interp_mode++;
    if (interp_mode > 3) interp_mode = 0;
    ui_request_redraw(UI_REDRAW_RENDER);
    osd_show(interp_mode_name(interp_mode), 0x07FF);
}

// down 短按：光标模式 固定选点 -> 自动追踪最高温 -> 隐藏
void func_bootsel_pushed(){
    cursor_mode++;
    if (cursor_mode > 2) cursor_mode = 0;
    flag_show_cursor = (cursor_mode != 2);
    ui_request_redraw(UI_REDRAW_FULL);
    static const char* mode_names[3] = {"CURSOR: NORMAL", "CURSOR: TRACK MAX", "CURSOR: OFF"};
    osd_show(mode_names[cursor_mode], 0xFFE0);
}

// down 长按：循环切换图像增强模式（STANDARD / AUTO GAIN / SMOOTH / HDR）
void func_bootsel_long_pushed(){
    image_mode++;
    if (image_mode > 3) image_mode = 0;
    ui_request_redraw(UI_REDRAW_VISUAL);
    osd_show(image_mode_name(image_mode), 0xFFE0);
}

void button_init(){
    pinMode(BUTTON_PIN, INPUT_PULLUP);
}

void button_loop(){
    diag_stage = 61;
    static unsigned long btn_pushed_start_time = 0;
    static bool btn_pushed = false;
    static bool btn_long_pushed = false;
    if (digitalRead(BUTTON_PIN) == BUTTON_TRIG_LEVEL) {
        if (millis() - btn_pushed_start_time >= BTN_LONG_PUSH_T) {
            if (!btn_long_pushed) {
                func_button_long_pushed();
                btn_long_pushed = true;
            }
        }
        vTaskDelay(5);
        if (digitalRead(BUTTON_PIN) == BUTTON_TRIG_LEVEL) { btn_pushed = true; }
    } else {
        btn_pushed_start_time = millis();
        if (btn_pushed) {
            if (!btn_long_pushed) { func_button_pushed(); }
        }
        btn_pushed = false;
        btn_long_pushed = false;
    }
}

void bootsel_loop(){
    diag_stage = 62;
    static unsigned long bootsel_pushed_start_time = 0;
    static bool bootsel_pushed = false;
    static bool bootsel_long_pushed = false;
    if (BOOTSEL) {
        if (millis() - bootsel_pushed_start_time >= BTN_LONG_PUSH_T) {
            if (!bootsel_long_pushed) {
                func_bootsel_long_pushed();
                bootsel_long_pushed = true;
            }
        }
        vTaskDelay(5);
        if (BOOTSEL) { bootsel_pushed = true; }
    } else {
        bootsel_pushed_start_time = millis();
        if (bootsel_pushed) {
            if (!bootsel_long_pushed) { func_bootsel_pushed(); }
        }
        bootsel_pushed = false;
        bootsel_long_pushed = false;
    }
}

#endif // BUTTON_H
