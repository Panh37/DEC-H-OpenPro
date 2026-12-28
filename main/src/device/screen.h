#ifndef SCREEN_H
#define SCREEN_H

#include <Arduino.h>
#include <TFT_eSPI.h>
#include "../shared_val.h"
#include "../comm_bus.h"
#include "../probe/def.h"
#include "bat.h"
#include "hardware/clocks.h"
#include "hardware/watchdog.h"

TFT_eSPI tft = TFT_eSPI();

#define SCREEN_BL_PIN 4
#define SCREEN_VDD 5
#define SCREEN_ROTATION 1
#define ROTATE 1

// 平滑的亮起
void smooth_on(){
   analogWrite(SCREEN_BL_PIN, 0);
   analogWriteFreq(10000);
   for(int i=0; i<brightness; i++){
      analogWrite(SCREEN_BL_PIN, i);
      delay(2);
   }
}

// 平滑的熄灭
void smooth_off(){
   analogWrite(SCREEN_BL_PIN, brightness);
   analogWriteFreq(10000);
   for(int i=brightness; i>3; i--){
      analogWrite(SCREEN_BL_PIN, i);
      delay(2);
   }
}

// 背光调节,会限制输入亮度在正确范围内
void set_brightness(int _brightness){
   if (_brightness < 255 && _brightness > 5){
      analogWriteFreq(10000);
      analogWrite(SCREEN_BL_PIN, _brightness);
      brightness = _brightness;
   }else if(_brightness >= 255){analogWrite(SCREEN_BL_PIN, 255); brightness=255;
   }else if(_brightness <= 5)   {analogWrite(SCREEN_BL_PIN, 5); brightness=5;
   }
}

// ================= 极客风 CLI 开机画面（真实系统信息） =================
#define BOOT_X0  22
#define BOOT_Y0  22

static inline uint16_t bootHex(uint32_t c){
   return tft.color565((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF);
}

static void boot_draw_hud(){
   const uint16_t c_dim = bootHex(0x3A4A68);
   tft.drawFastHLine(14, 12, 16, c_dim);  tft.drawFastVLine(14, 12, 16, c_dim);
   tft.drawFastHLine(250, 12, 16, c_dim); tft.drawFastVLine(265, 12, 16, c_dim);
   tft.drawFastHLine(14, 227, 16, c_dim); tft.drawFastVLine(14, 212, 16, c_dim);
   tft.drawFastHLine(250, 227, 16, c_dim); tft.drawFastVLine(265, 212, 16, c_dim);
}

static int boot_header_len = 0;

// 首行标题末尾的光标闪烁（等待初始化期间由 setup1 调用）
void boot_cursor(bool on){
   if (boot_header_len <= 0) return;
   uint16_t c_bg = bootHex(0x05070D);
   uint16_t c_blue = bootHex(0x4D6BFE);
   tft.fillRect(BOOT_X0 + boot_header_len * 6 + 2, BOOT_Y0, 6, 8, on ? c_blue : c_bg);
}

// 屏幕初始化后先画出黑底、HUD 角标和首行标题（等待硬件初始化期间显示）
void render_logo(){
   const uint16_t c_bg   = bootHex(0x05070D);
   const uint16_t c_cyan = bootHex(0x00E5FF);
   const uint16_t c_blue = bootHex(0x4D6BFE);
   tft.setRotation(ROTATE);
   tft.fillScreen(c_bg);
   tft.setTextSize(1);
   boot_draw_hud();
   const char* head = "> DEC-H BOOT  " DEC_H_VERSION;
   tft.setTextColor(c_cyan, c_bg);
   tft.setCursor(BOOT_X0, BOOT_Y0);
   tft.print(head);
   boot_header_len = (int)strlen(head);
   tft.fillRect(BOOT_X0 + boot_header_len * 6 + 2, BOOT_Y0, 6, 8, c_blue);
   tft.setTextColor(TFT_WHITE, TFT_BLACK);
}

// ===== 开机日志：按核心0真实进度分两段打印 =====
static int boot_line_idx = 0;
static const int BOOT_LH = 12;

static inline int boot_line_y(int idx){ return BOOT_Y0 + 13 + idx * BOOT_LH; }

static void boot_clear_line(int y){
   tft.fillRect(BOOT_X0, y, 236, 8, bootHex(0x05070D));
}

// 原地刷新一行（用于实时进度，不滚动）：逐字符带底色覆盖，避免闪烁
static void boot_draw_line(int idx, const char* str, uint16_t mainCol, uint16_t tailCol, int tailLen){
   int y = boot_line_y(idx);
   int len = (int)strlen(str);
   uint16_t c_bg = bootHex(0x05070D);
   const int pads = 34;
   for (int k = 0; k < pads; k++) {
      char c = (k < len) ? str[k] : ' ';
      uint16_t col = (tailLen && k < len && k >= len - tailLen) ? tailCol : mainCol;
      tft.setTextColor(col, c_bg);
      tft.setCursor(BOOT_X0 + k * 6, y);
      tft.print(c);
   }
}

// 逐字打印一行
static void boot_type_line(int idx, const char* str, uint16_t mainCol, uint16_t tailCol, int tailLen, int ms){
   int y = boot_line_y(idx);
   boot_clear_line(y);
   int len = (int)strlen(str);
   uint16_t c_bg = bootHex(0x05070D);
   for (int k = 0; k < len; k++) {
      uint16_t col = (tailLen && k >= len - tailLen) ? tailCol : mainCol;
      tft.setTextColor(col, c_bg);
      tft.setCursor(BOOT_X0 + k * 6, y);
      tft.print(str[k]);
      if (str[k] != ' ') delay(ms);
   }
}

static void boot_dots(char* db, int n){
   for (int i = 0; i < 10; i++) db[i] = (i < n) ? '.' : ' ';
   db[10] = 0;
}

// 第一段：实时等待并打印传感器上电/探测/读校准/配置TRIM/预热 全过程
void boot_log_part1(){
   const uint16_t c_green  = bootHex(0x3DFFA2);
   const uint16_t c_white  = bootHex(0xE6EEFF);
   const uint16_t c_red    = bootHex(0xFF4D4D);
   const uint16_t c_yellow = bootHex(0xFFD23D);
   char buf[56], db[12];

   tft.setTextSize(1);

   // 1) 等待上电/初始化：首行后光标闪烁
   bool cur = true;
   unsigned long lastBlink = millis();
   while (diag_boot_stage < 3) {
      if (millis() - lastBlink >= 380) {
         cur = !cur;
         boot_cursor(cur);
         lastBlink = millis();
      }
      delay(15);
   }
   boot_cursor(false);

   // 行0：实时探测 I2C0 0x1A（400kHz，真实重试次数与耗时）
   int idx = 0;
   int n = 1;
   unsigned long lastAnim = 0;
   while (diag_boot_stage < 4) {
      if (millis() - lastAnim > 120) {
         n++; if (n > 10) n = 1;
         lastAnim = millis();
      }
      boot_dots(db, n);
      snprintf(buf, sizeof(buf), "> PROBE 0x%02X %s TRY %lu",
               SENSOR_ADDRESS, db, (unsigned long)(diag_boot_probe_tries + 1));
      boot_draw_line(idx, buf, c_white, c_white, 0);
      delay(25);
   }
   snprintf(buf, sizeof(buf), "> HTPA 0x%02X ACK @%lums OK",
            SENSOR_ADDRESS, (unsigned long)diag_boot_ms_probe);
   boot_type_line(idx, buf, c_white, c_green, 2, 1);
   idx++;

   // 行1：实时读校准 EEPROM（失败显示 CAL RETRY n）
   n = 1; lastAnim = 0;
   while (diag_boot_stage < 5) {
      if (millis() - lastAnim > 120) {
         n++; if (n > 10) n = 1;
         lastAnim = millis();
      }
      if (diag_boot_retry_kind == 1 && diag_boot_retry > 0) {
         snprintf(buf, sizeof(buf), "> READ EEPROM  CAL RETRY %u", (unsigned)diag_boot_retry);
      } else {
         boot_dots(db, n);
         snprintf(buf, sizeof(buf), "> READ EEPROM %s", db);
      }
      boot_draw_line(idx, buf, c_white, c_white, 0);
      delay(25);
   }
   if (diag_sensor_ok) {
      snprintf(buf, sizeof(buf), "> HTPA ID 0x%08lX TBL %u @%lums OK",
               (unsigned long)diag_sensor_id, (unsigned)diag_sensor_tbl, (unsigned long)diag_boot_ms_eeprom);
      boot_type_line(idx, buf, c_white, c_green, 2, 1);
   } else {
      snprintf(buf, sizeof(buf), "> HTPA ID READ FAIL");
      boot_type_line(idx, buf, c_white, c_red, 4, 1);
   }
   idx++;

   // 行2：实时配置传感器 TRIM（失败显示 TRIM RETRY n）
   n = 1; lastAnim = 0;
   while (diag_boot_stage < 6) {
      if (millis() - lastAnim > 120) {
         n++; if (n > 10) n = 1;
         lastAnim = millis();
      }
      if (diag_boot_retry_kind == 2 && diag_boot_retry > 0) {
         snprintf(buf, sizeof(buf), "> TRIM REGS   TRIM RETRY %u", (unsigned)diag_boot_retry);
         boot_draw_line(idx, buf, c_yellow, c_yellow, 0);
      } else {
         boot_dots(db, n);
         snprintf(buf, sizeof(buf), "> SENSOR CONFIG %s", db);
         boot_draw_line(idx, buf, c_white, c_white, 0);
      }
      delay(25);
   }
   snprintf(buf, sizeof(buf), "> SENSOR CONFIG @%lums OK", (unsigned long)diag_boot_ms_config);
   boot_type_line(idx, buf, c_white, c_green, 2, 1);
   idx++;

   // 行3：预热采样进度条（真实完成的完整可发布测量帧数 0..BOOT_WARM_FRAMES）
   while (diag_boot_stage < 7) {
      int done = diag_boot_warm; if (done > BOOT_WARM_FRAMES) done = BOOT_WARM_FRAMES;
      int filled = done * 10 / BOOT_WARM_FRAMES;
      char bar[12];
      for (int i = 0; i < 10; i++) bar[i] = (i < filled) ? '#' : '.';
      bar[10] = 0;
      snprintf(buf, sizeof(buf), "> WARMUP %2d/%d [%s]", done, BOOT_WARM_FRAMES, bar);
      boot_draw_line(idx, buf, c_white, c_white, 0);
      delay(25);
   }
   if (diag_boot_stage == 8) {
      snprintf(buf, sizeof(buf), "> HTPA DEGRADED @%lums", (unsigned long)diag_boot_ms_ready);
      boot_type_line(idx, buf, c_white, c_red, 2, 1);
   } else {
      snprintf(buf, sizeof(buf), "> HTPA READY @%lums OK", (unsigned long)diag_boot_ms_ready);
      boot_type_line(idx, buf, c_white, c_green, 2, 1);
   }
   idx++;

   boot_line_idx = idx;
}

// 第二段：触摸/屏幕/系统信息，逐字打印
void boot_log_part2(){
   const uint16_t c_bg     = bootHex(0x05070D);
   const uint16_t c_cyan   = bootHex(0x00E5FF);
   const uint16_t c_blue   = bootHex(0x4D6BFE);
   const uint16_t c_green  = bootHex(0x3DFFA2);
   const uint16_t c_white  = bootHex(0xE6EEFF);
   const uint16_t c_red    = bootHex(0xFF4D4D);
   const uint16_t c_yellow = bootHex(0xFFD23D);
   char buf[56];
   int idx = boot_line_idx;

   tft.setTextSize(1);

   if (diag_touch_ok) boot_type_line(idx++, "> I2C1 TOUCH 0x15 ACK OK", c_white, c_green, 2, 1);
   else               boot_type_line(idx++, "> I2C1 TOUCH 0x15 ACK FAIL", c_white, c_red, 4, 1);
   boot_type_line(idx++, "> SPI TFT 280X240 DMA OK", c_white, c_green, 2, 1);

   uint32_t clkMHz = clock_get_hz(clk_sys) / 1000000UL;
   uint32_t rr = watchdog_hw->reason;
   const char* rst = (rr & 1) ? "WDT" : ((rr & 2) ? "SOFT" : "COLD");
   snprintf(buf, sizeof(buf), "> CLK %lu MHZ RST %s", (unsigned long)clkMHz, rst);
   boot_type_line(idx++, buf, c_white, c_white, 0, 1);

   snprintf(buf, sizeof(buf), "> CHIP %s", rp2040.getChipID());
   boot_type_line(idx++, buf, c_white, c_white, 0, 1);

   int heapKB = rp2040.getFreeHeap() / 1024;
   snprintf(buf, sizeof(buf), "> HEAP %d KB FREE", heapKB);
   boot_type_line(idx++, buf, c_white, c_white, 0, 1);

   snprintf(buf, sizeof(buf), "> BAT %.2fV %d%%", bat_v, (int)vbat_percent);
   boot_type_line(idx++, buf, c_white, c_white, 0, 1);

   snprintf(buf, sizeof(buf), "> STARTUP %lu MS %s", (unsigned long)diag_boot_ms_ready,
            (diag_boot_stage == 8) ? "DEGRADED" : "READY");
   boot_type_line(idx++, buf, diag_boot_stage == 8 ? c_yellow : c_white, c_white, 0, 1);

   snprintf(buf, sizeof(buf), "> CAL ERR %lu TRIM ERR %lu READ ERR %lu",
            (unsigned long)diag_cal_err, (unsigned long)diag_trim_err, (unsigned long)diag_read_err);
   boot_type_line(idx++, buf, c_white, c_white, 0, 1);

   snprintf(buf, sizeof(buf), "> BUILD %s %s", __DATE__, __TIME__);
   boot_type_line(idx++, buf, c_white, c_white, 0, 1);

   if (diag_last_stall_stage) {
      snprintf(buf, sizeof(buf), "> WDT RECOVERY STAGE %u", (unsigned)diag_last_stall_stage);
      boot_type_line(idx++, buf, c_yellow, c_yellow, 0, 1);
   }
   boot_type_line(idx++, "> BOOT SEQUENCE OK", c_white, c_green, 2, 1);

   // 末尾终端提示符 + 闪烁光标并停留
   int py = boot_line_y(idx) + 2;
   tft.setTextColor(c_cyan, c_bg);
   tft.setCursor(BOOT_X0, py);
   tft.print(">");
   for (int b = 0; b < 1; b++) {
      tft.fillRect(BOOT_X0 + 12, py, 6, 8, c_blue);
      delay(140);
      tft.fillRect(BOOT_X0 + 12, py, 6, 8, c_bg);
      delay(120);
   }
   tft.fillRect(BOOT_X0 + 12, py, 6, 8, c_blue);
   delay(250);

   tft.setTextColor(TFT_WHITE, TFT_BLACK);
}

// 开启屏幕：旋转方向只在这里设置一次，之后不再每帧重设
void screen_setup(){
   pinMode(SCREEN_BL_PIN, OUTPUT);
   digitalWrite(SCREEN_BL_PIN, LOW);
   pinMode(SCREEN_VDD, OUTPUT);
   digitalWrite(SCREEN_VDD, LOW);
   tft.init();
   tft.setRotation(ROTATE);
   tft.setSwapBytes(true);
   tft.initDMA();
   // 先画好黑底/首行，再打开背光，避免上电瞬间花屏闪烁
   render_logo();
   analogWriteFreq(10000);
   analogWrite(SCREEN_BL_PIN, brightness);
}

#endif // SCREEN_H
