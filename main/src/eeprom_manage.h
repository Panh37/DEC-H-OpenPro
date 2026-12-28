#ifndef EEPROM_MAN_H
#define EEPROM_MAN_H

#include <Arduino.h>
#include <EEPROM.h>
#include "shared_val.h"
#include "colormap.h"

#define EEPROM_CFG_SIZE 128

// 本版为保证长期运行稳定：运行期间不写 Flash/EEPROM（不写传感器 EEPROM，不改原厂标定），
// 设置只保存在内存中；每次开机回到下面这套默认值。
void eeprom_save_config(){
	// 保留空实现：不写 Flash
}

// 仅核心1（setup1）调用：默认开机状态
// AUTO GAIN / EDGE+ / TURBO / NUC 开启 / 自动追踪最高温 / 摄氏度
void load_settings(){
	brightness = 255;
	flag_use_kalman = false;
	interp_mode = 2;          // EDGE+
	flag_trace_max = false;
	flag_fahrenheit = false;  // 摄氏度
	cursor_mode = 1;          // 自动追踪最高温
	flag_show_cursor = true;
	flag_in_photo_mode = false;
	image_mode = 1;           // AUTO GAIN
	flag_use_nuc = true;
	cmap_now_choose = COLORMAP_TURBO;
	load_colormap(cmap_now_choose);
}

#endif
