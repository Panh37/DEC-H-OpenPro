#ifndef BAT_H
#define BAT_H

#include <Arduino.h>
#include "../shared_val.h"
#define BAT_ADC  26
float bat_v = 0.;

inline int map_float_to_int(float value, float in_min, float in_max, int out_min, int out_max) {
    return (int)((value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min);
}

// 将 3.55V ~ 4.2V 映射到 0 ~ 100%
inline int map_voltage_to_percentage(float voltage) {
    return map_float_to_int(voltage, 3.55, 4.2, 0, 100);
}

void v_to_percent(float voltage){
    int pct = map_voltage_to_percentage(voltage);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    vbat_percent = (uint8_t)pct;
}

// 立即采样一次（保留原硬件 ADC 分压比例 300K/680K 与百分比换算）
void bat_measure_now(){
    static const float r1 = 300., r2 = 680.;
    static const float coef = (r1 + r2) / r2;
    int adc_value = analogRead(BAT_ADC);
    bat_v = (float)adc_value / 1024. * 3.3 * coef;
    v_to_percent(bat_v);
}

void bat_init(){
    pinMode(BAT_ADC, INPUT);
    bat_measure_now();   // v6.3: 启动后立即得到真实电压，不再等 5 秒
}

void bat_loop(){
    diag_stage = 63;
    static unsigned long lastMillis = 0;
    static const long xWait = 5000;
    if (millis() - lastMillis >= xWait) {
        bat_measure_now();
        lastMillis = millis();
    }
}

#endif
