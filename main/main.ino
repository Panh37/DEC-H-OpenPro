
#include <Arduino.h>
// #include <Wire.h>
#include <FreeRTOS.h>
#include <EEPROM.h>
#include "src/wire.h"
#include "src/device/screen.h"
#include "src/device/touch.h"
#include "src/device/button.h"
#include "src/device/bat.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "src/probe/heimann_driver.hpp"
#include "src/software_timer.h"
#include "src/draw.h"
#include "src/colormap.h"
#include "src/eeprom_manage.h"
#include "src/device/serial_cli.h"


void setup() {
  // 读取上次看门狗重启前记录的核心1卡死现场（watchdog scratch 寄存器跨复位保留）
  if (watchdog_hw->scratch[4] == 0x5A17C0DEu) {
    diag_last_stall_stage = (uint8_t)watchdog_hw->scratch[5];
    diag_last_stall_loops = watchdog_hw->scratch[6];
    watchdog_hw->scratch[4] = 0;
  }
  diag_boot_t0 = millis();
  serial_cli_init();
  load_settings();
  sensor_power_on();
  diag_boot_stage = 1;
  delay(150);                 // 上电稳定（原 1000ms；探测失败会自动重试）
  diag_boot_stage = 2;
  sensor_init();

  for(int i=0;i<BOOT_WARM_FRAMES;i++){
    sensor_loop();
    diag_boot_warm = (uint8_t)(i + 1);
    delay(1);
  }
  // 先记录探头通信结果，再放行核心1打印（避免核心1先看到阶段7而读到旧值）
  diag_sensor_id = (uint32_t)id;
  diag_sensor_tbl = tablenumber;
  diag_sensor_ok = (id != 0UL && id != 0xFFFFFFFFUL && tablenumber != 0 && tablenumber != 0xFFFF);
  prob_status = PROB_READY;
  diag_boot_ms_ready = millis() - diag_boot_t0;
  diag_boot_stage = 7;
  flag_sensor_ok = true;
}


void loop() {
  sensor_loop();
  serial_cli_loop();   // 串口命令放在核心0，避免跨核 USB 访问

  // 看门狗：核心1 至少完成过一次主循环后，若超过 8 秒没有心跳才判定卡死并自动重启
  static unsigned long last_chk = 0;
  if (diag_loops > 0 && flag_sensor_ok && millis() - last_chk > 500) {
    last_chk = millis();
    if (millis() - diag_hb_ms > 8000) {
      if (Serial) {
        Serial.printf("CORE1 STALL stage=%u loops=%lu hb_age=%lu ms -> reboot\n",
                      (unsigned)diag_stage, (unsigned long)diag_loops, (unsigned long)(millis() - diag_hb_ms));
        Serial.flush();
      }
      delay(20);
      watchdog_hw->scratch[4] = 0x5A17C0DEu;
      watchdog_hw->scratch[5] = diag_stage;
      watchdog_hw->scratch[6] = diag_loops;
      watchdog_hw->scratch[7] = diag_hb_ms;
      watchdog_reboot(0, 0, 0);
    }
  }
}

void setup1() {
  diag_hb_ms = millis();
  screen_setup();
  // 第一段日志：实时跟随核心0的初始化进度（上电→探测→读校准 EEPROM→配置→预热）
  boot_log_part1();
  touch_setup();
  button_init();   // 原开源代码漏掉了按键初始化，GPIO24 悬空会导致随机触发暂停/插值切换
  bat_init();
  // 真实探测触摸芯片 I2C 应答（Wire1，地址 0x15）
  Wire1.beginTransmission(I2C_ADDR_CST816T);
  diag_touch_ok = (Wire1.endTransmission() == 0);
  // 第二段日志：触摸/屏幕/系统信息
  boot_log_part2();
  // 只清理热图/信息栏不会覆盖到的边缘区域，避免整屏黑一下造成闪屏
  tft.setRotation(ROTATE);
  tft.fillRect(0, 0, 280, UI_IMG_Y, TFT_BLACK);
  tft.fillRect(0, UI_IMG_Y + UI_IMG_H, 280, 240 - (UI_IMG_Y + UI_IMG_H), TFT_BLACK);
  tft.fillRect(0, 0, UI_IMG_X, 240, TFT_BLACK);
  tft.fillRect(UI_IMG_X + UI_IMG_W, 0, 280 - (UI_IMG_X + UI_IMG_W), 240, TFT_BLACK);
  screen_loop();
  // 若本次开机是看门狗从核心1卡死中恢复的，在屏幕上提示几秒（不接电脑也能知道发生过卡死）
  if (diag_last_stall_stage) {
    char sb[24];
    snprintf(sb, sizeof(sb), "STALL REC: %u", (unsigned)diag_last_stall_stage);
    osd_show(sb, 0xF800);
    osd_until_ms = millis() + 4000;
  }
}

void loop1() {
  diag_stage = 1;
  screen_loop();
  diag_stage = 2;
  button_loop();
  diag_stage = 3;
  bootsel_loop();
  diag_stage = 4;
  touch_loop();
  diag_stage = 5;
  bat_loop();
  diag_loops++;
  diag_hb_ms = millis();
  delay(8);
}