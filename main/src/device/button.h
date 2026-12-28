#ifndef BUTTON_H
#define BUTTON_H

#include <Arduino.h>
#include "../shared_val.h"
#include "../colormap.h"
#define BTN_LONG_PUSH_T 1000
#define BUTTON_PIN 24
#define BUTTON_TRIG_LEVEL LOW


void func_button_pushed(){
  // 否则切换拍照模式
    flag_in_photo_mode = !flag_in_photo_mode;
}


void func_button_long_pushed(){
    // 长按拍摄键：NEAREST -> BICUBIC -> EDGE+ 循环
    interp_mode++;
    if (interp_mode > 2) interp_mode = 0;
    flag_clear_cursor = true;       // 若处于暂停(PAUSE)状态，立即按新模式重绘
    osd_show(interp_mode_name(interp_mode), 0x07FF);
}

void func_bootsel_pushed(){
    // down 短按：循环切换光标模式 固定选点 -> 自动追踪最高温 -> 隐藏
    cursor_mode++;
    if (cursor_mode > 2) cursor_mode = 0;
    flag_show_cursor = (cursor_mode != 2);
    if (flag_in_photo_mode == true) {flag_clear_cursor = true;} // 拍照模式下按下这个键重新刷新画面
    static const char* mode_names[3] = {"CURSOR: NORMAL", "CURSOR: TRACK MAX", "CURSOR: OFF"};
    osd_show(mode_names[cursor_mode], 0xFFE0);
}

void func_bootsel_long_pushed(){
    // 长按 down：循环切换图像增强/增益模式（STANDARD / AUTO GAIN / SMOOTH / HDR）
    image_mode++;
    if (image_mode > 3) image_mode = 0;
    flag_clear_cursor = true; // 暂停状态下也立刻重绘
    osd_show(image_mode_name(image_mode), 0xFFE0);
}

void button_init(){
    pinMode(BUTTON_PIN, INPUT_PULLUP);
}

void button_loop(){
    diag_stage = 61;
    static unsigned long btn_pushed_start_time =  0;
    static bool btn_pushed = false;
    static bool btn_long_pushed = false;
    if (digitalRead(BUTTON_PIN) == BUTTON_TRIG_LEVEL){  // 按钮1触发 
        if (millis() - btn_pushed_start_time >= BTN_LONG_PUSH_T){
            if (!btn_long_pushed){
            func_button_long_pushed();
            btn_long_pushed = true;
            }
        }
        vTaskDelay(5);
        if (digitalRead(BUTTON_PIN) == BUTTON_TRIG_LEVEL){btn_pushed=true;}
    }else{
        btn_pushed_start_time = millis();
        if (btn_pushed) {
            if (!btn_long_pushed){func_button_pushed();}
        }
        btn_pushed=false;
        btn_long_pushed = false;
    }
}

void bootsel_loop(){
    diag_stage = 62;
    static unsigned long bootsel_pushed_start_time =  0;
    static bool bootsel_pushed = false;
    static bool bootsel_long_pushed = false;
    if (BOOTSEL){  // 长按
         if (millis() - bootsel_pushed_start_time >= BTN_LONG_PUSH_T){
             if (!bootsel_long_pushed){
              func_bootsel_long_pushed();
              bootsel_long_pushed = true;
            }
         } 
         vTaskDelay(5);
         if (BOOTSEL){bootsel_pushed=true;}
      }else{
         bootsel_pushed_start_time = millis();
         if (bootsel_pushed) {  // 短按
          if (!bootsel_long_pushed){func_bootsel_pushed();}
         }
         bootsel_pushed=false;
         bootsel_long_pushed = false;
      }

}

#endif // BUTTON_H