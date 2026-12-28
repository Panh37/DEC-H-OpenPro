#ifndef EEPROM_MAN_H
#define EEPROM_MAN_H

#include <Arduino.h>
#include <EEPROM.h>
#include "shared_val.h"
#include "colormap.h"

#define EEPROM_CFG_SIZE 128

// 本版为保证长期运行稳定：运行期间不主动写 Flash（避免与测温时序/双核冲突），
// 设置只保存在内存中；仅在启动时读取旧固件保存过的伪彩索引。
void eeprom_save_config(){
	// 保留空实现：不写 Flash
}

void load_settings(){
	// 开机默认：最高亮度 + 自动追踪最高温 + 双三次插值 + 摄氏度 + TURBO 伪彩
	// 运行期间不写 Flash，设置仅在内存中生效，每次开机都回到这套默认值
	brightness = 255;
	flag_use_kalman = false;
	interp_mode = 2;          // EDGE+：保边降噪 + 高精度双三次插值
	flag_trace_max = false;
	flag_fahrenheit = false;  // 摄氏度
	cursor_mode = 1;          // 自动追踪最高温
	flag_show_cursor = true;
	cmap_now_choose = COLORMAP_TURBO;
	load_colormap(cmap_now_choose);
}

#endif
