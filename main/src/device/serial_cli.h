#ifndef SERIAL_CLI_H
#define SERIAL_CLI_H

// ============================================================================
// serial_cli.h — v6.3 串口命令（核心0）+ 跨核 UI 命令邮箱交接 + HTA1 非阻塞图传
//   * 核心0只解析命令/读写测量帧/发送串口；UI 状态修改全部经邮箱交给核心1
//   * HTA1 4125 字节协议保持不变；从 latest 完整测量帧一次性快照打包
//   * 发送按 Serial.availableForWrite() 分段，USB 断开或 500ms 无进展放弃
// ============================================================================
#include <Arduino.h>
#include <ctype.h>
#include <stdarg.h>
#include "pico/bootrom.h"
#include "../shared_val.h"
#include "../comm_bus.h"
#include "../probe/heimann_driver.hpp"
#include "../colormap.h"
#include "../device/bat.h"
#include "../hta1.h"
#include "../thermal_algo.h"

static char cli_line[96];
static uint8_t cli_len = 0;
static Hta1Tx cli_tx;
static bool cli_tx_inited = false;
static bool cli_tx_single_req = false;
static uint32_t cli_last_stream = 0;
static uint32_t cli_last_sent_seq = 0;

// ---------------------------------------------------------------------------
// CLI 文本输出封装：HTA1 二进制帧正在发送时，文本回复先进入延迟缓冲，
// 等当前帧完整发完（或 500ms 超时/USB 断开放弃）后再输出，
// 避免文本字节插入 4125 字节图传帧中间造成数据损坏。
// ---------------------------------------------------------------------------
static char cli_defer_buf[1280];
static uint16_t cli_defer_len = 0;

struct CliOut {
   // 帧发送结束后调用：把延迟的文本回复写出去
   void flush(){
      if (cli_defer_len == 0) return;
      if (cli_tx.active) return;            // 仍在校验帧发送中：继续等待
      if (!Serial) { cli_defer_len = 0; return; }
      Serial.write((const uint8_t*)cli_defer_buf, (size_t)cli_defer_len);
      cli_defer_len = 0;
   }
   void raw(const char* s, size_t n){
      if (cli_tx.active) {                  // 不得打断二进制帧
         if (cli_defer_len + n <= sizeof(cli_defer_buf)) {
            memcpy(cli_defer_buf + cli_defer_len, s, n);
            cli_defer_len = (uint16_t)(cli_defer_len + n);
         }
         return;                            // 缓冲满时丢弃多余文本，优先保证图传完整
      }
      flush();
      if (!Serial) return;
      Serial.write((const uint8_t*)s, n);
   }
   int printf(const char* fmt, ...){
      char tmp[192];
      va_list ap;
      va_start(ap, fmt);
      int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
      va_end(ap);
      if (n <= 0) return n;
      size_t len = (size_t)n;
      if (len >= sizeof(tmp)) len = sizeof(tmp) - 1;
      raw(tmp, len);
      return n;
   }
   void println(const char* s){
      raw(s, strlen(s));
      raw("\r\n", 2);
   }
   // 忽略图传状态、立即输出（重启进下载模式前使用）
   void force(const char* s, size_t n){
      cli_tx.active = false;
      cli_tx.pos = 0;
      cli_defer_len = 0;
      if (Serial) Serial.write((const uint8_t*)s, n);
   }
};
static CliOut cli_out;

// ---------------------------------------------------------------------------
// 核心1：执行邮箱中的 UI 命令，发布新 UI 状态后再清除 pending
// ---------------------------------------------------------------------------
void apply_ui_command(){
   uint8_t type; int16_t arg; uint32_t seq;
   if (!ui_cmd_peek(&type, &arg, &seq)) return;
   char b[24];
   switch (type) {
      case UI_CMD_SET_INTERP:
         if (arg >= 0) interp_mode = (uint8_t)constrain((int)arg, 0, 3);
         else { interp_mode++; if (interp_mode > 3) interp_mode = 0; }
         ui_request_redraw(UI_REDRAW_RENDER);
         osd_show(interp_mode_name(interp_mode), 0x07FF);
         break;
      case UI_CMD_SET_CMAP:
         if (arg >= 0) {
            cmap_now_choose = (uint8_t)constrain((int)arg, 0, COLORMAP_GRAYS);
            load_colormap(cmap_now_choose);
         } else if (arg == -2) {
            priv_cmap();
         } else {
            next_cmap();
         }
         ui_request_redraw(UI_REDRAW_RENDER);
         snprintf(b, sizeof(b), "CMAP: %s", colormap_name(cmap_now_choose));
         osd_show(b, 0xFFFF);
         break;
      case UI_CMD_SET_BRIGHT:
         set_brightness(constrain((int)arg, 5, 255));
         break;
      case UI_CMD_TOGGLE_UNIT:
         flag_fahrenheit = !flag_fahrenheit;
         ui_request_redraw(UI_REDRAW_RENDER);
         osd_show(flag_fahrenheit ? "UNIT: F" : "UNIT: C", 0xFFFF);
         break;
      case UI_CMD_SET_IMAGE:
         if (arg >= 0) image_mode = (uint8_t)constrain((int)arg, 0, 3);
         else { image_mode++; if (image_mode > 3) image_mode = 0; }
         ui_request_redraw(UI_REDRAW_VISUAL);
         osd_show(image_mode_name(image_mode), 0xFFE0);
         break;
      case UI_CMD_TOGGLE_NUC:
         flag_use_nuc = !flag_use_nuc;
         ui_request_redraw(UI_REDRAW_VISUAL);
         osd_show(flag_use_nuc ? "NUC ON" : "NUC OFF", 0xFFE0);
         break;
      case UI_CMD_NUC_RESET:
         algo_nuc_reset();
         ui_request_redraw(UI_REDRAW_VISUAL);
         osd_show("NUC RESET", 0xFFE0);
         break;
      default:
         break;
   }
   publish_ui_status();   // 执行完成后的新 UI 状态先发布
   ui_cmd_finish(seq);    // 再清除 pending，核心0随后读取状态并响应
}

// 核心0：投递命令并等待执行完成
static bool cli_ui_cmd(uint8_t type, int16_t arg, uint32_t timeout_ms = 250){
   uint32_t seq = ui_cmd_post(type, arg);
   uint32_t t0 = millis();
   while (ui_cmd_done_seq() != seq) {
      if ((uint32_t)(millis() - t0) > timeout_ms) return false;
      delay(1);
   }
   return true;
}

// ---------------------------------------------------------------------------
// HTA1 图传（非阻塞）
// ---------------------------------------------------------------------------
static void hta1_try_start(uint32_t now, bool single_req){
   if (cli_tx.active) return;
   ThermalFrame* f = frame_bus_latest();
   bool fresh = f && f->seq != 0 && frame_age_valid(now, f->ms, 1500);
   if (!fresh || !frame_hta_valid(f)) {
      if (single_req) {
         cli_out.println("HTA1 suppressed: no fresh valid measurement frame");
      }
      return;
   }
   UiStatus s = ui_status_snapshot();
   uint16_t n = hta1_build_packet(f, s.bat_v, s.fahrenheit ? 1 : 0, cli_tx.buf);
   if (n == HTA1_PACKET_LEN) {
      hta1_tx_begin(&cli_tx, now);
      cli_last_sent_seq = f->seq;
   }
}

static void hta1_pump_tx(uint32_t now){
   if (!cli_tx_inited) { hta1_tx_init(&cli_tx); cli_tx_inited = true; }
   if (!cli_tx.active) { cli_out.flush(); return; } // 帧已发完：输出期间延迟的 CLI 文本
   int avail = (int)Serial.availableForWrite();
   bool connected = (bool)Serial;
   uint8_t* ptr = nullptr;
   int n = hta1_tx_next(&cli_tx, avail, now, connected, &ptr);
   if (n > 0 && ptr) {
      Serial.write(ptr, (size_t)n);
   }
   if (!cli_tx.active) cli_out.flush(); // 本帧完成/超时放弃后立即输出延迟文本
}

// ---------------------------------------------------------------------------
// 帮助 / 信息 / 诊断
// ---------------------------------------------------------------------------
static void cli_help(){
   cli_out.println("=== DEC-H OpenPro v6.5 commands ===");
   cli_out.println("? h  help              i  device info");
   cli_out.println("f    one frame         s  toggle stream (4 Hz)");
   cli_out.println("u    C/F toggle        o [0..3] NEAREST/BICUBIC/EDGE+/EDGE PRO");
   cli_out.println("c [0..8] colormap      b [5..255] brightness");
   cli_out.println("g [0..3] image mode    n  toggle NUC      z  reset NUC offsets");
   cli_out.println("v    battery voltage   d  diagnostics");
   cli_out.println("r    reboot to UF2 bootloader");
}

static void cli_info(){
   UiStatus s = ui_status_snapshot();
   ThermalFrame* f = frame_bus_latest();
   uint32_t now = millis();
   cli_out.printf("Firmware: DEC-H OpenPro %s\n", DEC_H_VERSION);
   cli_out.printf("Sensor: Heimann HTPA32x32d (I2C0 0x%02X, EEPROM 0x%02X)\n", SENSOR_ADDRESS, EEPROM_ADDRESS);
   cli_out.printf("EEPROM: ID 0x%08lX  TBL %u (expected %u)  CAL %s\n",
      (unsigned long)diag_sensor_id, (unsigned)diag_sensor_tbl, (unsigned)TABLENUMBER,
      diag_table_match ? "OK" : "TABLE MISMATCH");
   cli_out.printf("MBIT 0x%02X  CLK 0x%02X  TRIM %s  cal_err=%lu trim_err=%lu read_err=%lu\n",
      (unsigned)diag_mbit, (unsigned)diag_clk,
      (diag_trim_err == 0) ? "OK" : "ERR",
      (unsigned long)diag_cal_err, (unsigned long)diag_trim_err, (unsigned long)diag_read_err);
   if (diag_sensor_degraded) cli_out.println("WARN: sensor boot DEGRADED (warmup timeout, background retry continues)");
   cli_out.printf("Touch: CST816T @0x15 %s\n", diag_touch_ok ? "OK" : "FAIL");
   cli_out.printf("Battery: %.2fV (%d%%)\n", s.bat_v, (int)s.bat_pct);
   if (f && f->seq != 0) {
      bool ageOk = frame_age_valid(now, f->ms, 1500);
      bool statOk = ageOk && frame_stats_valid(f);
      if (statOk) {
         cli_out.printf("Tmax/Tmin/Tavg: %.2f / %.2f / %.2f C  (real measurement, ROI y=3..29 x=3..29, 729 px)\n",
            celsius_from_q8(f->high), celsius_from_q8(f->low), celsius_from_q8(f->mean));
      } else {
         cli_out.printf("Tmax/Tmin/Tavg: -- (measurement not trustworthy: cal=%u roiClipped=%u ageOk=%u)\n",
            (unsigned)f->calibrated, (unsigned)f->roiClipped, (unsigned)ageOk);
      }
      cli_out.printf("Frame: seq=%lu age=%lums clipped=%u htaValid=%u\n",
         (unsigned long)f->seq, (unsigned long)(now - f->ms), (unsigned)f->clipped,
         (unsigned)(frame_age_valid(now, f->ms, 1500) && frame_hta_valid(f)));
   } else {
      cli_out.println("Tmax/Tmin/Tavg: -- (no frame yet)");
   }
   cli_out.printf("Interpolation: %s  Unit: %s\n", interp_mode_name(s.interp_mode), s.fahrenheit ? "F" : "C");
   cli_out.printf("Colormap: %d (%s)  Brightness: %d  Image mode: %d (%s)\n",
      (int)s.cmap, colormap_name(s.cmap), (int)s.brightness, (int)s.image_mode,
      image_mode_name(s.image_mode));
   cli_out.printf("NUC: %s  CLAHE: %s  Stream: %s  Paused: %u  Cursor: %u\n",
      s.nuc_on ? "ON" : "OFF", s.clahe_on ? "ON" : "OFF", flag_streaming ? "ON" : "OFF",
      (unsigned)s.paused, (unsigned)s.cursor_mode);
}

static void cli_diag(){
   // 先取心跳快照再取 now，避免跨核刷新造成下溢
   uint32_t hb = diag_hb_ms;
   uint32_t now = millis();
   UiStatus s = ui_status_snapshot();
   ThermalFrame* f = frame_bus_latest();
   uint32_t seq = (f) ? f->seq : 0;
   uint32_t age = (f) ? (uint32_t)(now - f->ms) : 0;
   uint32_t shown = s.shown_seq;
   uint32_t fps10 = diag_fps_x10;
   float fps = (float)fps10 / 10.0f;
   uint32_t noise_mK = (uint32_t)((int64_t)s.noiseQ8 * 1000LL / 2560LL);
   uint32_t heap = (uint32_t)rp2040.getFreeHeap();
   bool valid = (f && frame_age_valid(now, f->ms, 1500) && frame_hta_valid(f)) ? true : false;
   cli_out.printf("core1 hb_age=%lu ms loops=%lu stage=%u reboots=%lu last_stall_stage=%u\n",
      (unsigned long)((uint32_t)(now - hb)), (unsigned long)diag_loops, (unsigned)diag_stage,
      (unsigned long)diag_reboots, (unsigned)diag_last_stall_stage);
   cli_out.printf("seq=%lu age_ms=%lu dt_ms=%lu fps=%.1f calc_us=%lu shown=%lu draws=%lu render_us=%lu\n",
      (unsigned long)seq, (unsigned long)age, (unsigned long)diag_dt_ms, fps,
      (unsigned long)diag_calc_us, (unsigned long)shown, (unsigned long)s.draws,
      (unsigned long)s.render_us);
   cli_out.printf("pause=%u replaced=%lu cal_err=%lu trim_err=%lu read_err=%lu blind_a=%u status=0x%02X\n",
      (unsigned)s.paused, (unsigned long)frame_bus_replaced(), (unsigned long)diag_cal_err,
      (unsigned long)diag_trim_err, (unsigned long)diag_read_err, (unsigned)diag_blind_alpha, (unsigned)diag_status);
   cli_out.printf("Ta_dK=%u PTAT=%u VDD=%u clipped=%u valid=%u noise_mK=%lu heap=%lu\n",
      (unsigned)diag_Ta, (unsigned)diag_ptat, (unsigned)diag_vdd,
      (unsigned)(f ? f->clipped : 0), (unsigned)valid, (unsigned long)noise_mK, (unsigned long)heap);
}

// ---------------------------------------------------------------------------
// 命令处理
// ---------------------------------------------------------------------------
static void cli_process(char *cmd){
   char *p = cmd;
   while (*p == ' ' || *p == '\r' || *p == '\n' || *p == '\t') p++;
   if (*p == 0) return;
   char c = (char)tolower((unsigned char)p[0]);
   int arg = atoi(p + 1);
   UiStatus s;
   switch (c) {
      case '?': case 'h': cli_help(); break;
      case 'i': cli_info(); break;
      case 'f': cli_tx_single_req = true; break;
      case 's':
         flag_streaming = !flag_streaming;
         cli_out.printf("stream %s\n", flag_streaming ? "ON" : "OFF");
         if (flag_streaming) cli_last_stream = 0;
         break;
      case 'u':
         if (cli_ui_cmd(UI_CMD_TOGGLE_UNIT, 0)) {
            s = ui_status_snapshot();
            cli_out.printf("unit %s\n", s.fahrenheit ? "F" : "C");
         } else cli_out.println("ERR: core1 timeout");
         break;
      case 'o': {
         int16_t a = (p[1]) ? (int16_t)constrain(arg, 0, 3) : (int16_t)-1;
         if (cli_ui_cmd(UI_CMD_SET_INTERP, a)) {
            s = ui_status_snapshot();
            cli_out.printf("interpolation %u (%s)\n", (unsigned)s.interp_mode, interp_mode_name(s.interp_mode));
         } else cli_out.println("ERR: core1 timeout");
         break;
      }
      case 'c':
         if (cli_ui_cmd(UI_CMD_SET_CMAP, (p[1]) ? (int16_t)constrain(arg, 0, COLORMAP_GRAYS) : (int16_t)-1)) {
            s = ui_status_snapshot();
            cli_out.printf("colormap %d (%s)\n", (int)s.cmap, colormap_name(s.cmap));
         } else cli_out.println("ERR: core1 timeout");
         break;
      case 'b':
         if (p[1]) {
            if (cli_ui_cmd(UI_CMD_SET_BRIGHT, (int16_t)constrain(arg, 5, 255))) {
               s = ui_status_snapshot();
               cli_out.printf("brightness %d\n", (int)s.brightness);
            } else cli_out.println("ERR: core1 timeout");
         }
         break;
      case 'g': {
         int16_t a = (p[1]) ? (int16_t)constrain(arg, 0, 3) : (int16_t)-1;
         if (cli_ui_cmd(UI_CMD_SET_IMAGE, a)) {
            s = ui_status_snapshot();
            cli_out.printf("image mode %d (%s)\n", (int)s.image_mode, image_mode_name(s.image_mode));
         } else cli_out.println("ERR: core1 timeout");
         break;
      }
      case 'n':
         if (cli_ui_cmd(UI_CMD_TOGGLE_NUC, 0)) {
            s = ui_status_snapshot();
            cli_out.printf("NUC %s\n", s.nuc_on ? "ON" : "OFF");
         } else cli_out.println("ERR: core1 timeout");
         break;
      case 'z':
         if (cli_ui_cmd(UI_CMD_NUC_RESET, 0)) cli_out.println("NUC offsets reset");
         else cli_out.println("ERR: core1 timeout");
         break;
      case 'd': cli_diag(); break;
      case 'v':
         s = ui_status_snapshot();
         cli_out.printf("%.2fV %d%%\n", s.bat_v, (int)s.bat_pct);
         break;
      case 'r':
         cli_out.force("rebooting to bootloader...\r\n", 28);
         delay(50);
         reset_usb_boot(0, 0);
         break;
      default:
         cli_out.printf("unknown command: %s (type ?)\n", p);
         break;
   }
}

void serial_cli_init(){
   Serial.begin(115200);
}

// 核心0主循环中调用：处理串口输入与非阻塞图传；不阻塞传感器状态机
void serial_cli_loop(){
   static bool banner_printed = false;
   if (!banner_printed && Serial) {
      banner_printed = true;
      cli_out.println("DEC-H OpenPro v6.5 ready. Type ? for help.");
      if (diag_last_stall_stage) {
         cli_out.printf("NOTE: last core1 stall recovered, stage=%u loops=%lu\n",
                       (unsigned)diag_last_stall_stage, (unsigned long)diag_last_stall_loops);
      }
   }
   while (Serial.available()) {
      char ch = (char)Serial.read();
      if (ch == '\n' || ch == '\r') {
         cli_line[cli_len] = 0;
         cli_len = 0;
         cli_process(cli_line);
      } else if (cli_len < sizeof(cli_line) - 1) {
         cli_line[cli_len++] = ch;
      }
   }
   uint32_t now = millis();
   hta1_pump_tx(now);
   if (!cli_tx.active) {
      bool single = cli_tx_single_req;
      cli_tx_single_req = false;
      bool streamDue = flag_streaming && ((uint32_t)(now - cli_last_stream) >= 250);
      if (single) {
         hta1_try_start(now, true);
      } else if (streamDue) {
         ThermalFrame* f = frame_bus_latest();
         if (f && f->seq != cli_last_sent_seq) {
            cli_last_stream = now;
            hta1_try_start(now, false);
         } else if (f) {
            cli_last_stream = now; // 相同序号不重复发送
         }
      }
   }
}

#endif
