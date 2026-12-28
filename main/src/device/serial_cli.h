#ifndef SERIAL_CLI_H
#define SERIAL_CLI_H

// 串口命令行 + 上位机图传（免费开源，不写 Flash）
#include <Arduino.h>
#include <ctype.h>
#include "pico/bootrom.h"
#include "../shared_val.h"
#include "../probe/heimann_driver.hpp"
#include "../colormap.h"
#include "bat.h"

static char cli_line[80];
static uint8_t cli_len = 0;
static unsigned long cli_last_stream = 0;

// 二进制帧：'H''T''A''1' + uint16 w + uint16 h + uint8 flags
//           + float[1024] 温度(摄氏度) + float[4] max/min/avg/电压 + uint32 crc
static void cli_send_frame(){
   while (prob_lock || pix_cp_lock) { delay(1); }
   prob_lock = true;
   static float temps[32 * 32];
   for (int m = 0; m < 32; m++) {
      for (int n = 0; n < 32; n++) {
         temps[m * 32 + n] = (float)data_pixel[m][n] / 10.0f - 273.15f;
      }
   }
   prob_lock = false;

   const uint8_t magic[4] = {'H', 'T', 'A', '1'};
   Serial.write(magic, 4);
   uint16_t w = 32, h = 32;
   Serial.write((const uint8_t*)&w, 2);
   Serial.write((const uint8_t*)&h, 2);
   uint8_t flags = flag_fahrenheit ? 1 : 0;
   Serial.write(flags);
   Serial.write((const uint8_t*)temps, sizeof(temps));
   float extra[4] = {
      (float)T_max / 10.0f - 273.15f,
      (float)T_min / 10.0f - 273.15f,
      (float)T_avg / 10.0f - 273.15f,
      bat_v
   };
   Serial.write((const uint8_t*)extra, sizeof(extra));

   uint32_t crc = 0x12345678u;
   const uint8_t *p = (const uint8_t*)temps;
   for (size_t i = 0; i < sizeof(temps); i++) { crc ^= p[i]; crc = (crc << 1) | (crc >> 31); }
   p = (const uint8_t*)extra;
   for (size_t i = 0; i < sizeof(extra); i++) { crc ^= p[i]; crc = (crc << 1) | (crc >> 31); }
   Serial.write((const uint8_t*)&crc, 4);
}

static void cli_help(){
   Serial.println(F("=== DEC-H open firmware commands ==="));
   Serial.println(F("?  help            i  device info"));
   Serial.println(F("f  one frame       s  toggle stream (4 Hz)"));
   Serial.println(F("u  C/F toggle      o [0..2] NEAREST/BICUBIC/EDGE+"));
   Serial.println(F("c  colormap 0..8   b  brightness 5..255"));
   Serial.println(F("g  image mode (STD/AUTO/SMOOTH/HDR)"));
   Serial.println(F("r  reboot to UF2   v  battery voltage"));
   Serial.println(F("d  core1 diag (heartbeat/stage)"));
   Serial.println(F("n  toggle NUC       z  reset NUC offsets"));
}

static void cli_info(){
   Serial.printf("Firmware: DEC-H open pro-features %s\n", DEC_H_VERSION);
   Serial.printf("Sensor: Heimann HTPAd 32x32 (I2C 0x%02X)\n", SENSOR_ADDRESS);
   Serial.printf("Battery: %.2fV (%d%%)\n", bat_v, vbat_percent);
   Serial.printf("Tmax/Tmin/Tavg: %.2f / %.2f / %.2f C\n",
      (float)T_max/10.0f-273.15f, (float)T_min/10.0f-273.15f, (float)T_avg/10.0f-273.15f);
   Serial.printf("Interpolation: %s  Unit: %s\n",
      interp_mode_name(interp_mode), flag_fahrenheit?"F":"C");
   Serial.printf("Colormap: %d  Brightness: %d  Stream: %s\n",
      cmap_now_choose, brightness, flag_streaming?"ON":"OFF");
   Serial.printf("Image mode: %d (%s)\n", image_mode, image_mode_name(image_mode));
   Serial.printf("NUC: %s  CLAHE: %s (weight %u/4)  Detail: x%d.%02d\n",
      flag_use_nuc?"ON":"OFF", (image_mode==0)?"OFF":"ON", (unsigned)he_weight,
      1 + (int)detail_gain_q8() / 256, (int)((detail_gain_q8() % 256) * 100 + 128) / 256);
   Serial.printf("Sensor EEPROM: ID 0x%08lX TBL %u ok=%d touch=%d\n",
      (unsigned long)diag_sensor_id, (unsigned)diag_sensor_tbl, (int)diag_sensor_ok, (int)diag_touch_ok);
}

static void cli_process(char *cmd){
   char *p = cmd;
   while (*p == ' ' || *p == '\r' || *p == '\n') p++;
   if (*p == 0) return;
   char c = (char)tolower((unsigned char)p[0]);
   int arg = atoi(p + 1);
   switch (c) {
      case '?': case 'h': cli_help(); break;
      case 'i': cli_info(); break;
      case 'f': cli_send_frame(); break;
      case 's': flag_streaming = !flag_streaming; Serial.printf("stream %s\n", flag_streaming?"ON":"OFF"); break;
      case 'u': flag_fahrenheit = !flag_fahrenheit; osd_show(flag_fahrenheit ? "UNIT: F" : "UNIT: C", 0xFFFF); Serial.printf("unit %s\n", flag_fahrenheit?"F":"C"); break;
      case 'o':
         if (p[1]) interp_mode = (uint8_t)constrain(arg, 0, 2);
         else { interp_mode++; if (interp_mode > 2) interp_mode = 0; }
         flag_clear_cursor = true;
         osd_show(interp_mode_name(interp_mode), 0x07FF);
         Serial.printf("interpolation %u (%s)\n", (unsigned)interp_mode, interp_mode_name(interp_mode));
         break;
      case 'c': if (p[1]) { cmap_now_choose = constrain(arg, 0, COLORMAP_GRAYS); load_colormap(cmap_now_choose); flag_clear_cursor = true; char b[24]; snprintf(b, sizeof(b), "CMAP: %s", colormap_name(cmap_now_choose)); osd_show(b, 0xFFFF); Serial.printf("colormap %d\n", cmap_now_choose); } break;
      case 'b': if (p[1]) { set_brightness(constrain(arg, 5, 255)); Serial.printf("brightness %d\n", brightness); } break;
      case 'g': image_mode++; if (image_mode > 3) image_mode = 0; flag_clear_cursor = true; osd_show(image_mode_name(image_mode), 0xFFE0); Serial.printf("image mode %d (%s)\n", image_mode, image_mode_name(image_mode)); break;
      case 'd': Serial.printf("core1 hb_age=%lu ms loops=%lu stage=%u reboots=%lu last_stall_stage=%u\n",
                    (unsigned long)(millis() - diag_hb_ms), (unsigned long)diag_loops,
                    (unsigned)diag_stage, (unsigned long)diag_reboots,
                    (unsigned)diag_last_stall_stage); break;
      case 'n': flag_use_nuc = !flag_use_nuc; osd_show(flag_use_nuc ? "NUC ON" : "NUC OFF", 0xFFE0); Serial.printf("NUC %s\n", flag_use_nuc?"ON":"OFF"); break;
      case 'z': nuc_reset(); Serial.printf("NUC offsets reset\n"); break;
      case 'v': Serial.printf("%.2fV %d%%\n", bat_v, vbat_percent); break;
      case 'r': Serial.println("rebooting to bootloader..."); delay(50); reset_usb_boot(0, 0); break;
      default: Serial.printf("unknown command: %s (type ?)\n", p); break;
   }
}

void serial_cli_init(){
   Serial.begin(115200);
}

void serial_cli_loop(){
   static bool banner_printed = false;
   if (!banner_printed && Serial) {
      banner_printed = true;
      Serial.println(F("DEC-H open firmware ready. Type ? for help."));
      if (diag_last_stall_stage) {
        Serial.printf("NOTE: last core1 stall recovered, stage=%u loops=%lu\n",
                      (unsigned)diag_last_stall_stage, (unsigned long)diag_last_stall_loops);
      }
   }
   while (Serial.available()) {
      char ch = (char)Serial.read();
      if (ch == '\n' || ch == '\r') {
         cli_line[cli_len] = 0;
         cli_process(cli_line);
         cli_len = 0;
      } else if (cli_len < sizeof(cli_line) - 1) {
         cli_line[cli_len++] = ch;
      }
   }
   if (flag_streaming && (millis() - cli_last_stream >= 250)) {
      cli_last_stream = millis();
      cli_send_frame();
   }
}

#endif
