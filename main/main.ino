#include <Arduino.h>
#include <FreeRTOS.h>
#include <EEPROM.h>
#include "src/wire.h"
#include "src/comm_bus.h"
#include "src/shared_val.h"
#include "src/device/screen.h"
#include "src/device/touch.h"
#include "src/device/button.h"
#include "src/device/bat.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "src/probe/heimann_driver.hpp"
#include "src/software_timer.h"
#include "src/thermal_algo.h"
#include "src/hta1.h"
#include "src/colormap.h"
#include "src/draw.h"
#include "src/eeprom_manage.h"
#include "src/device/serial_cli.h"

// ============================================================================
// 核心0：串口初始化、传感器供电、EEPROM 校准读取、采集状态机、温度计算、
//         完整测量帧发布、串口打包输出、核心1心跳监控
// ============================================================================
void setup() {
  // 读取上次看门狗重启前记录的核心1卡死现场（watchdog scratch 跨复位保留）
  if (watchdog_hw->scratch[4] == 0x5A17C0DEu) {
    diag_last_stall_stage = (uint8_t)watchdog_hw->scratch[5];
    diag_last_stall_loops = watchdog_hw->scratch[6];
    watchdog_hw->scratch[4] = 0;
  }
  frame_bus_init();
  diag_boot_t0 = millis();
  serial_cli_init();

  // 1) 传感器上电稳定
  sensor_power_on();
  diag_boot_stage = 1;
  delay(150);

  // 2) I2C 探测（400kHz；1MHz 下自研 Wire 的软件探测半周期为 0us）
  sensor_bus_begin();
  diag_boot_probe_tries = 0;
  diag_boot_stage = 3;
  while (!sensor_probe_once()) {
    diag_boot_probe_tries++;
    diag_boot_retry_kind = 3;
    diag_boot_retry = (uint8_t)(diag_boot_probe_tries > 255 ? 255 : diag_boot_probe_tries);
    delay(200);
  }
  diag_boot_retry_kind = 0; diag_boot_retry = 0;
  diag_boot_ms_probe = millis() - diag_boot_t0;

  // 3) 读取并校验 128 字节头部 + 行式校准矩阵；失败每 200ms 重试（屏幕显示 CAL RETRY）
  diag_boot_stage = 4;
  for (;;) {
    if (read_eeprom_checked()) break;
    diag_cal_err++;
    diag_boot_retry_kind = 1;
    diag_boot_retry = (uint8_t)(diag_cal_err > 255 ? 255 : diag_cal_err);
    delay(200);
  }
  diag_sensor_id = id;
  diag_sensor_tbl = tablenumber;
  diag_table_match = (tablenumber == TABLENUMBER);
  diag_cal_reason = diag_table_match ? 0 : 1;
  diag_sensor_ok = true;
  diag_boot_retry_kind = 0; diag_boot_retry = 0;
  diag_boot_ms_eeprom = millis() - diag_boot_t0;
  prob_status = PROB_INITIALIZING;
  sensor_prepare_after_eeprom();   // 切到 1MHz 传感器采集时钟并计算缩放/转换时间

  // 4) 唤醒 + 原厂 TRIM1~TRIM7 配置；失败显示 TRIM RETRY 并重试
  diag_boot_stage = 5;
  for (;;) {
    bool ok = write_sensor_byte(SENSOR_ADDRESS, CONFIGURATION_REGISTER, 0x01);
    if (ok) ok = write_calibration_settings_to_sensor();
    if (ok) break;
    diag_trim_err++;
    diag_boot_retry_kind = 2;
    diag_boot_retry = (uint8_t)(diag_trim_err > 255 ? 255 : diag_trim_err);
    delay(100);
  }
  diag_boot_retry_kind = 0; diag_boot_retry = 0;
  diag_boot_ms_config = millis() - diag_boot_t0;
  prob_status = PROB_PREPARING;

  // 5) 采集状态机：BLIND -> PTAT -> VDD -> ...；预热 = 2 幅真正可发布的完整温度帧
  sensor_start_acquisition();
  diag_boot_stage = 6;
  {
    uint32_t tWarm = millis();
    while (diag_boot_warm < BOOT_WARM_FRAMES) {
      if (sensor_loop()) diag_boot_warm++;
      delay(1);
      if ((uint32_t)(millis() - tWarm) > 20000UL) break; // 传感器异常不永久卡启动
    }
  }
  // v6.5: 预热 20s 超时仍未有足够有效帧 -> 明确的传感器降级状态（不假装 READY）
  bool warmOk = (diag_boot_warm >= BOOT_WARM_FRAMES);
  diag_sensor_degraded = !warmOk;
  prob_status = warmOk ? PROB_READY : PROB_DEGRADED;
  diag_boot_ms_ready = millis() - diag_boot_t0;
  diag_boot_stage = warmOk ? 7 : 8;   // 7=READY 8=预热超时降级（继续后台重试采集）
  flag_sensor_ok = 1;
}

void loop() {
  sensor_loop();        // 非阻塞采集状态机（成功发布一帧返回 true）
  serial_cli_loop();    // 串口命令 / 邮箱响应 / HTA1 非阻塞图传

  // 看门狗：核心1 至少完成过一次主循环后，超过 8 秒无心跳判定卡死并重启
  uint32_t hb = diag_hb_ms;        // 先取心跳快照
  uint32_t now = millis();         // 再取当前时间，避免跨核刷新造成下溢误重启
  if (wdt_should_reboot(hb, now, diag_loops, flag_sensor_ok != 0, 8000)) {
    if (Serial) {
      Serial.printf("CORE1 STALL stage=%u loops=%lu hb_age=%lu ms -> reboot\n",
                    (unsigned)diag_stage, (unsigned long)diag_loops, (unsigned long)(now - hb));
      Serial.flush();
    }
    delay(20);
    watchdog_hw->scratch[4] = 0x5A17C0DEu;
    watchdog_hw->scratch[5] = diag_stage;
    watchdog_hw->scratch[6] = diag_loops;
    watchdog_hw->scratch[7] = hb;
    watchdog_reboot(0, 0, 0);
  }
}

// ============================================================================
// 核心1：加载 UI 设置、屏幕、开机日志、触摸、按键、电池、图像增强、显示重建、
//         UI 命令执行、UI 快照发布
// ============================================================================
void setup1() {
  frame_bus_init();
  diag_hb_ms = millis();
  load_settings();        // UI 默认值只在核心1设置
  screen_setup();
  // 第一段日志：实时跟随核心0的初始化进度
  boot_log_part1();
  touch_setup();
  button_init();
  bat_init();             // 启动后立即测一次真实电池电压
  // 真实探测触摸芯片 I2C 应答（Wire1，地址 0x15）
  Wire1.beginTransmission(I2C_ADDR_CST816T);
  diag_touch_ok = (Wire1.endTransmission() == 0);
  // 第二段日志：触摸/屏幕/系统信息
  boot_log_part2();
  // 只清理热图/信息栏不会覆盖到的边缘区域，避免整屏黑一下造成闪屏
  tft.fillRect(0, 0, 280, UI_IMG_Y, TFT_BLACK);
  tft.fillRect(0, UI_IMG_Y + UI_IMG_H, 280, 240 - (UI_IMG_Y + UI_IMG_H), TFT_BLACK);
  tft.fillRect(0, 0, UI_IMG_X, 240, TFT_BLACK);
  tft.fillRect(UI_IMG_X + UI_IMG_W, 0, 280 - (UI_IMG_X + UI_IMG_W), 240, TFT_BLACK);
  screen_loop();
  if (diag_last_stall_stage) {
    char sb[24];
    snprintf(sb, sizeof(sb), "STALL REC: %u", (unsigned)diag_last_stall_stage);
    osd_show(sb, 0xF800, 4000);
  }
}

void loop1() {
  apply_ui_command();     // 执行核心0投递的 UI 命令邮箱
  screen_loop();          // 事件驱动显示重建
  button_loop();
  bootsel_loop();
  touch_loop();
  bat_loop();
  publish_ui_status();    // 发布 UI 状态快照给核心0
  diag_loops++;
  diag_hb_ms = millis();
  delay(3);
}
