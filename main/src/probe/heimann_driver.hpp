/*** PROGRAMM INFO***************************************************************************************
  source code for HTPAd RP2040 driver
  name:           RP2040_HTPAd_32x32
  version/date:   2.2-rp2040branch / 01 Jan 2025 (v6.3 measurement-chain rewrite)
  programmer:     Umeko (umeko@stu.xmu.edu.cn)
*********************************************************************************************************/
#ifndef HEIMANN_DRIVER_HPP
#define HEIMANN_DRIVER_HPP
/*** PROGRAMM INFO***************************************************************************************
  source code for ESP32 and HTPAd Application Shield
  name:           ESP32_HTPAd_32x32.ino
  version/date:   2.2 / 20 Dec 2022
  programmer:     Heimann Sensor GmbH / written by Dennis Pauer (pauer@heimannsensor.com)
*********************************************************************************************************/
// ============================================================================
// v6.3 真实测温链（只读传感器/EEPROM，不写传感器 EEPROM、不写 Flash）：
//   原始数据 -> 原厂 EEPROM 参数补偿(热漂移/电偏置/VDD/PixC) -> 温度 LUT(Q4->Q8)
//   -> Q8 坏点修复 -> MAX/MIN/AVG 统计 -> 发布完整 ThermalFrame（三缓冲）
// 采集改为非阻塞状态机：BLIND 首次校准 -> PTAT -> VDD -> 交替；每 10 幅图像
// 额外 BLIND；EOC 轮询带超时；读完最后一块先启动下一次转换再计算当前帧。
// ============================================================================

#include <Arduino.h>
#include <math.h>
#ifdef HOST_SIM
#include "wire.h"          // 主机测试桩（tests/stubs/wire.h）
#else
#include "../wire.h"
#endif
#include "def.h"
#include "../comm_bus.h"

#define I2C_BUFFER_LENGTH 300
#define MLX_VDD  11
#define MLX_SDA  12
#define MLX_SCL  13

// ---------------------------------------------------------------------------
// 原厂特性结构（保持不变）
// ---------------------------------------------------------------------------
struct characteristics {
  unsigned short NumberOfPixel;
  unsigned char NumberOfBlocks;
  unsigned char RowPerBlock;
  unsigned short PixelPerBlock;
  unsigned short PixelPerColumn;
  unsigned short PixelPerRow;
  unsigned char AllowedDeadPix;
  unsigned short TableNumber;
  unsigned short TableOffset;
  unsigned char PTATPos;
  unsigned char VDDPos;
  unsigned char PTATVDDSwitch;
  unsigned char CyclopsActive;
  unsigned char CyclopsPos;
  unsigned char DataPos;
};

characteristics DevConst = {
  NUMBER_OF_PIXEL,
  NUMBER_OF_BLOCKS,
  ROW_PER_BLOCK,
  PIXEL_PER_BLOCK,
  PIXEL_PER_COLUMN,
  PIXEL_PER_ROW,
  ALLOWED_DEADPIX,
  TABLENUMBER,
  TABLEOFFSET,
  PTAT_POS,
  VDD_POS,
  PTAT_VDD_SWITCH,
  ATC_ACTIVE,
  ATC_POS,
  DATA_POS,
};

// ---------------------------------------------------------------------------
// EEPROM 数据
// ---------------------------------------------------------------------------
unsigned char mbit_calib, bias_calib, clk_calib, bpa_calib, pu_calib;
unsigned char mbit_user, bias_user, clk_user, bpa_user, pu_user;
unsigned char nrofdefpix, gradscale, vddscgrad, vddscoff, epsilon, lastepsilon, arraytype;
unsigned char deadpixmask[ALLOWED_DEADPIX];
signed char globaloff;
signed short thgrad[PIXEL_PER_COLUMN][PIXEL_PER_ROW];
unsigned short tablenumber, vddth1, vddth2, ptatth1, ptatth2, ptatgr, globalgain;
unsigned short deadpixadr[ALLOWED_DEADPIX];
signed short thoffset[PIXEL_PER_COLUMN][PIXEL_PER_ROW];
signed short vddcompgrad[ROW_PER_BLOCK * 2][PIXEL_PER_ROW];
signed short vddcompoff[ROW_PER_BLOCK * 2][PIXEL_PER_ROW];
uint32_t id;
unsigned long ptatoff;
float ptatgr_float, ptatoff_float, pixcmin, pixcmax, bw;
uint32_t pixc_static[NUMBER_OF_PIXEL];        // v6.3: 静态 PixC（不再 malloc）

// ---------------------------------------------------------------------------
// 传感器数据
// ---------------------------------------------------------------------------
unsigned short data_pixel[PIXEL_PER_COLUMN][PIXEL_PER_ROW];   // 原始 ADC 值
unsigned char RAMoutput[2 * NUMBER_OF_BLOCKS + 2][BLOCK_LENGTH]; // 10 x 258
unsigned short eloffset[ROW_PER_BLOCK * 2][PIXEL_PER_ROW];       // 8 x 32（整数视图，用于温度补偿）
int32_t eloffset_q8[ROW_PER_BLOCK * 2][PIXEL_PER_ROW];           // v6.5: Q8 定点电偏置历史（带小数位）
bool    eloffset_inited = false;                                 // 首次真实 BLIND 是否已初始化
uint16_t blind_conv_count = 0;                                   // 已完成的 BLIND 转换次数（电偏置滤波用）
uint8_t  diag_blind_alpha = 0;                                   // 最近一次 BLIND 平滑系数（诊断：1/2=128,1/4=64,1/8=32）
uint16_t ptat_buffer[PTAT_BUFFER_SIZE];
uint16_t vdd_buffer[VDD_BUFFER_SIZE];
uint8_t use_ptat_buffer = 0, ptat_i = 0;
uint8_t use_vdd_buffer = 0, vdd_i = 0;
uint16_t ptat_av_uint16 = 0, vdd_av_uint16 = 0, Ta = 0;
uint8_t statusreg = 0;

uint32_t gradscale_div = 1, vddscgrad_div = 1, vddscoff_div = 1;
float Ta_calc_tmp = 0;

// 版本兼容保留（旧变量名，避免其它文件引用时缺失）
bool flag_min_max_initaled = false;
uint8_t x_max = 0, y_max = 0, x_min = 0, y_min = 0;

// ---------------------------------------------------------------------------
// 采集状态机
// ---------------------------------------------------------------------------
enum {
  ACQ_IDLE = 0,
  ACQ_WAIT = 1,     // 等待转换时间 75%（最多 10ms）
  ACQ_POLL = 2,     // 轮询 EOC、校验状态、读取上下半区
  ACQ_RETRY = 3     // 错误退避后重试（必要时重写 TRIM）
};

bool     acq_ready = false;
uint8_t  acq_state = ACQ_IDLE;
bool     cur_blind = false;
bool     cur_vdd = false;
uint8_t  cur_block = 0;
bool     img_vdd = false;           // 当前正常图像类型：false=PTAT, true=VDD
bool     blind_pending = true;      // 下一次转换是否为 BLIND
bool     have_ptat = false, have_vdd = false;
uint16_t images_done = 0;           // 已完成的正常图像数
uint32_t acq_conv_us = 0, acq_wait_us = 0, acq_timeout_us = 0;
uint32_t acq_t_start = 0, acq_t_poll = 0, acq_retry_at = 0;
uint32_t acq_frame_t0 = 0;   // 当前完整图像（block0 开始）的起始时间（micros）
uint8_t  acq_err_consec = 0;
bool     acq_need_trim = false;

// ---------------------------------------------------------------------------
// 基础小工具
// ---------------------------------------------------------------------------
static inline uint16_t drv_rd16(const uint8_t* p){ return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline uint16_t drv_be16(const uint8_t* p){ return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }
static inline uint32_t drv_rd32(const uint8_t* p){
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline float drv_rdf(const uint8_t* p){ float f; memcpy(&f, p, 4); return f; }
static inline int16_t drv_s16(const uint8_t* p){ return (int16_t)drv_rd16(p); }

// ---------------------------------------------------------------------------
// EEPROM 连续块读取：任意短读/NAK 直接失败（不再返回残留数据）
// ---------------------------------------------------------------------------
bool read_EEPROM_block(uint16_t addr, uint8_t* buf, uint16_t len){
  uint16_t done = 0;
  uint8_t chunk[128];
  while (done < len) {
    uint16_t n = len - done;
    if (n > sizeof(chunk)) n = sizeof(chunk);
    Wire.beginTransmission(EEPROM_ADDRESS);
    Wire.write((uint8_t)((addr + done) >> 8));
    Wire.write((uint8_t)((addr + done) & 0xFF));
    if (Wire.endTransmission(false) != 0) return false;
    uint16_t got = (uint16_t)Wire.requestFrom((uint8_t)EEPROM_ADDRESS, (size_t)n);
    if (got != n) {
      while (Wire.available()) (void)Wire.read();
      return false;
    }
    for (uint16_t i = 0; i < n; i++) {
      if (!Wire.available()) return false;
      buf[done + i] = (uint8_t)Wire.read();
    }
    done += n;
  }
  return true;
}

// 坏点地址映射：raw>=512 从 512 开始即执行下半区行翻转（原版 >512 导致 512 映射错误）
inline uint16_t map_deadpix_addr(uint16_t raw){
  if (raw < (NUMBER_OF_PIXEL / 2)) return raw;
  // 向下半区原始地址翻转：实际行 = 31 - row, 列不变
  int32_t v = (int32_t)NUMBER_OF_PIXEL + (int32_t)(NUMBER_OF_PIXEL / 2) - (int32_t)raw
            + 2 * (int32_t)(raw % PIXEL_PER_ROW) - (int32_t)PIXEL_PER_ROW;
  if (v < 0) v = 0;
  if (v > 1023) v = 1023;
  return (uint16_t)v;
}

// ---------------------------------------------------------------------------
// 读取并校验 EEPROM（128 字节头部 + 行式校准矩阵 + 静态 PixC 计算）
// 失败返回 false（调用方每 200ms 重试并显示 CAL RETRY）
// ---------------------------------------------------------------------------
bool read_eeprom_arrays();

bool read_eeprom_checked(){
  uint8_t hdr[128];
  if (!read_EEPROM_block(0x0000, hdr, 128)) return false;

  // ---- 头部字段（使用 memcpy 读取浮点，避免未对齐/严格别名） ----
  float pixcmin_l   = drv_rdf(hdr + E_PIXCMIN_1);
  float pixcmax_l   = drv_rdf(hdr + E_PIXCMAX_1);
  uint8_t gradscale_l = hdr[E_GRADSCALE];
  uint16_t table_l  = drv_rd16(hdr + E_TABLENUMBER1);
  uint8_t epsilon_l = hdr[E_EPSILON];
  uint8_t mbit_l    = hdr[E_MBIT_CALIB];
  uint8_t bias_l    = hdr[E_BIAS_CALIB];
  uint8_t clk_l     = hdr[E_CLK_CALIB];
  uint8_t bpa_l     = hdr[E_BPA_CALIB];
  uint8_t pu_l      = hdr[E_PU_CALIB];
  uint8_t arraytype_l = hdr[E_ARRAYTYPE];
  uint16_t vddth1_l = drv_rd16(hdr + E_VDDTH1_1);
  uint16_t vddth2_l = drv_rd16(hdr + E_VDDTH2_1);
  float ptatgr_l    = drv_rdf(hdr + E_PTATGR_1);
  float ptatoff_l   = drv_rdf(hdr + E_PTATOFF_1);
  uint16_t ptatth1_l = drv_rd16(hdr + E_PTATTH1_1);
  uint16_t ptatth2_l = drv_rd16(hdr + E_PTATTH2_1);
  uint8_t vddscgrad_l = hdr[E_VDDSCGRAD];
  uint8_t vddscoff_l  = hdr[E_VDDSCOFF];
  int8_t  globaloff_l = (int8_t)hdr[E_GLOBALOFF];
  uint16_t globalgain_l = drv_rd16(hdr + E_GLOBALGAIN_1);
  uint32_t id_l      = drv_rd32(hdr + E_ID1);
  uint8_t nrofdef_l  = hdr[E_NROFDEFPIX];

  // ---- 合法性检查 ----
  if (id_l == 0UL || id_l == 0xFFFFFFFFUL) return false;
  if (table_l == 0 || table_l == 0xFFFF) return false;
  if (nrofdef_l > ALLOWED_DEADPIX) return false;
  if (ptatth1_l == ptatth2_l) return false;
  if (epsilon_l < 1 || epsilon_l > 100) return false;
  if (globalgain_l == 0 || globalgain_l == 0xFFFF) return false;
  if (gradscale_l > 30 || vddscgrad_l > 30 || vddscoff_l > 30) return false;
  if (!isfinite(pixcmin_l) || !isfinite(pixcmax_l) || !isfinite(ptatgr_l) || !isfinite(ptatoff_l)) return false;
  if (pixcmax_l < pixcmin_l) return false;
  // 拒绝明显损坏的全 0xFF TRIM 数据（其它保留位不拒绝，保持整字节写入原厂行为）
  if (mbit_l == 0xFF && bias_l == 0xFF && clk_l == 0xFF && bpa_l == 0xFF && pu_l == 0xFF) return false;

  // ---- 提交头部 ----
  pixcmin = pixcmin_l; pixcmax = pixcmax_l;
  gradscale = gradscale_l; vddscgrad = vddscgrad_l; vddscoff = vddscoff_l;
  tablenumber = table_l; epsilon = epsilon_l;
  mbit_calib = mbit_l; bias_calib = bias_l; clk_calib = clk_l; bpa_calib = bpa_l; pu_calib = pu_l;
  arraytype = arraytype_l;
  vddth1 = vddth1_l; vddth2 = vddth2_l;
  ptatgr_float = ptatgr_l; ptatoff_float = ptatoff_l;
  ptatth1 = ptatth1_l; ptatth2 = ptatth2_l;
  globaloff = globaloff_l; globalgain = globalgain_l;
  id = id_l; nrofdefpix = nrofdef_l;
  return read_eeprom_arrays();
}

// 读取坏点表/热梯度/热偏置/P_ij(同时计算静态 PixC)/VDD 校准矩阵
// 温度梯度、偏置、PixC 按整行 64 字节读取：上半区行号直接用，下半区 实际行号=47-EEPROM行号
// VDD 数组 8 行：上 4 行直接用，下 4 行 实际行号=11-EEPROM行号
bool read_eeprom_arrays(){
  uint8_t rowbuf[64];

  // ---- DeadPixAdr / DeadPixMask ----
  if (nrofdefpix > 0) {
    uint8_t buf[ALLOWED_DEADPIX * 2];
    if (!read_EEPROM_block(E_DEADPIXADR, buf, (uint16_t)(2 * nrofdefpix))) return false;
    for (int i = 0; i < nrofdefpix; i++) {
      uint16_t raw = drv_rd16(buf + 2 * i);
      if (raw >= NUMBER_OF_PIXEL) return false;
      deadpixadr[i] = map_deadpix_addr(raw);
    }
    uint8_t mbuf[ALLOWED_DEADPIX];
    if (!read_EEPROM_block(E_DEADPIXMASK, mbuf, (uint16_t)nrofdefpix)) return false;
    for (int i = 0; i < nrofdefpix; i++) deadpixmask[i] = mbuf[i];
  } else {
    for (int i = 0; i < ALLOWED_DEADPIX; i++) { deadpixadr[i] = 0; deadpixmask[i] = 0; }
  }

  // ---- Thgrad / ThOffset / P_ij (各行 64 字节, 32 个 16bit) ----
  bool pixc_ok = true;
  for (int r = 0; r < 32; r++) {
    int ar = (r < 16) ? r : (47 - r);
    if (!read_EEPROM_block((uint16_t)(E_THGRAD + r * 64), rowbuf, 64)) return false;
    for (int n = 0; n < 32; n++) thgrad[ar][n] = drv_s16(rowbuf + 2 * n);

    if (!read_EEPROM_block((uint16_t)(E_THOFFSET + r * 64), rowbuf, 64)) return false;
    for (int n = 0; n < 32; n++) thoffset[ar][n] = drv_s16(rowbuf + 2 * n);

    if (!read_EEPROM_block((uint16_t)(E_PIJ + r * 64), rowbuf, 64)) return false;
    for (int n = 0; n < 32; n++) {
      uint16_t pij = drv_rd16(rowbuf + 2 * n);
      // 原厂标定公式（初始化阶段允许 double）：
      // PixC = (PixCmin + (PixCmax-PixCmin)*Pij/65535) * epsilon * globalgain / 1000000
      double v = (double)pixcmin + ((double)pixcmax - (double)pixcmin) * (double)pij / 65535.0;
      v = v * (double)epsilon * (double)globalgain / 1000000.0;
      uint32_t pc = (uint32_t)(v + 0.5);
      if (pc == 0 || pc > 0x7FFFFFFFu) pixc_ok = false; // v6.4: 拒绝溢出 int32 的异常 PixC
      pixc_static[ar * PIXEL_PER_ROW + n] = pc;
    }
  }
  if (!pixc_ok) return false;

  // ---- VddCompGrad / VddCompOff（8 行 x 64 字节） ----
  for (int r = 0; r < ROW_PER_BLOCK * 2; r++) {
    int ar = (r < ROW_PER_BLOCK) ? r : (11 - r);
    if (!read_EEPROM_block((uint16_t)(E_VDDCOMPGRAD + r * 64), rowbuf, 64)) return false;
    for (int n = 0; n < 32; n++) vddcompgrad[ar][n] = drv_s16(rowbuf + 2 * n);
    if (!read_EEPROM_block((uint16_t)(E_VDDCOMPOFF + r * 64), rowbuf, 64)) return false;
    for (int n = 0; n < 32; n++) vddcompoff[ar][n] = drv_s16(rowbuf + 2 * n);
  }
  lastepsilon = epsilon;
  return true;
}

// 兼容旧接口名
void read_eeprom(){ (void)read_eeprom_checked(); }

// ---------------------------------------------------------------------------
// 传感器寄存器访问（全部传播真实错误状态）
// ---------------------------------------------------------------------------
bool write_sensor_byte(uint8_t deviceaddress, uint8_t registeraddress, uint8_t input){
  Wire.beginTransmission(deviceaddress);
  Wire.write(registeraddress);
  Wire.write(input);
  return (Wire.endTransmission() == 0);
}

bool write_calibration_settings_to_sensor(){
  bool ok = true;
  ok = write_sensor_byte(SENSOR_ADDRESS, TRIM_REGISTER1, mbit_calib) && ok; delay(5);
  ok = write_sensor_byte(SENSOR_ADDRESS, TRIM_REGISTER2, bias_calib) && ok; delay(5);
  ok = write_sensor_byte(SENSOR_ADDRESS, TRIM_REGISTER3, bias_calib) && ok; delay(5);
  ok = write_sensor_byte(SENSOR_ADDRESS, TRIM_REGISTER4, clk_calib) && ok; delay(5);
  ok = write_sensor_byte(SENSOR_ADDRESS, TRIM_REGISTER5, bpa_calib) && ok; delay(5);
  ok = write_sensor_byte(SENSOR_ADDRESS, TRIM_REGISTER6, bpa_calib) && ok; delay(5);
  ok = write_sensor_byte(SENSOR_ADDRESS, TRIM_REGISTER7, pu_calib) && ok; delay(5);
  return ok;
}

// 读取传感器寄存器：短读/NAK 返回 false，禁止使用残留数据
bool read_sensor_register(uint16_t addr, uint8_t* dest, uint16_t n){
  Wire.beginTransmission(SENSOR_ADDRESS);
  Wire.write((uint8_t)addr);
  if (Wire.endTransmission(false) != 0) return false;
  uint16_t got = (uint16_t)Wire.requestFrom((uint8_t)SENSOR_ADDRESS, (size_t)n);
  if (got != n) {
    while (Wire.available()) (void)Wire.read();
    return false;
  }
  for (uint16_t i = 0; i < n; i++) {
    if (!Wire.available()) return false;
    dest[i] = (uint8_t)Wire.read();
  }
  return true;
}

// ---------------------------------------------------------------------------
// 启动辅助
// ---------------------------------------------------------------------------
void sensor_power_on(){
  pinMode(MLX_VDD, OUTPUT);
  digitalWrite(MLX_VDD, LOW);
  prob_status = PROB_CONNECTING;
}

void sensor_bus_begin(){
  Wire.setSDA(MLX_SDA);
  Wire.setSCL(MLX_SCL);
  Wire.setClock(CLOCK_EEPROM);   // 启动探测与 EEPROM 读取使用 400kHz（1MHz 下半周期为 0us）
  Wire.begin();
  Wire.setTimeout(25, true);     // 传感器 Wire 超时 25ms，超时后自动重新初始化总线
}

bool sensor_probe_once(){
  Wire.beginTransmission(SENSOR_ADDRESS);
  return (Wire.endTransmission() == 0);
}

// 校准读取完成后调用：切到 1MHz 采集时钟并计算定点缩放/转换时间
void sensor_prepare_after_eeprom(){
  gradscale_div = (uint32_t)1UL << (gradscale & 31);
  vddscgrad_div = (uint32_t)1UL << (vddscgrad & 31);
  vddscoff_div  = (uint32_t)1UL << (vddscoff & 31);
  Wire.setClock(CLOCK_SENSOR);   // 1MHz 传感器正常采集
  diag_mbit = mbit_calib;
  diag_clk  = clk_calib;
}

// 转换时间（64 位中间变量）：与 calc_timert 同源，单位为微秒
uint32_t sensor_conv_us(){
  uint32_t clk = 1000000UL + (uint32_t)((uint64_t)12000000ULL * (uint64_t)(clk_calib & 63) / 63ULL);
  if (clk == 0) clk = 1000000UL;
  uint32_t m = (uint32_t)(mbit_calib & 15);
  uint64_t factor = ((uint64_t)1ULL << m) + 4ULL;
  uint64_t us64 = (uint64_t)32000000ULL * factor / (uint64_t)clk;
  if (us64 < 100ULL) us64 = 100ULL;
  if (us64 > 2000000ULL) us64 = 2000000ULL;
  return (uint32_t)us64;
}

// 兼容旧接口（已不使用 Timer 中断）
uint16_t calc_timert(uint8_t clk, uint8_t mbit){
  (void)clk; (void)mbit;
  uint32_t us = sensor_conv_us();
  return (uint16_t)(us > 65000UL ? 65000UL : us);
}

// ---------------------------------------------------------------------------
// 电偏置 BLIND 数据 -> eloffset（slots 4/5，独立于正常图像块缓存）
// v6.5：带小数位（Q8）的指数平滑，恢复并改进原厂 10 点移动平均：
//   * 首次真实 BLIND：α=1 直接初始化
//   * 随后 5 次 BLIND（启动稳定阶段）：α=1/2 快速跟随
//   * 正常稳定阶段：α=1/8；检测到整体电漂移（256 个电偏置均值变化 >= 32 ADC 计数）
//     时提升为 α=1/4
//   * 历史值保留 Q8 小数位（eloffset_q8），小幅漂移不会因整数四舍五入而停滞；
//     温度补偿使用四舍五入后的整数视图 eloffset
//   * 8x32 组电偏置（上下半区各 4 行循环），任一采样噪声都会影响每隔 4 行的像元，
//     因此必须平滑后再进入补偿
// ---------------------------------------------------------------------------
#define ELOFFSET_FAST_BLINDS   5      // 初始化后快速跟随（α=1/2）的 BLIND 次数
#define ELOFFSET_DRIFT_Q8      (32 * 256) // 整体漂移阈值：32 个 ADC 计数（Q8）
void apply_blind_offsets(){
  uint16_t rawTop[ROW_PER_BLOCK][PIXEL_PER_ROW];
  uint16_t rawBot[ROW_PER_BLOCK][PIXEL_PER_ROW];
  int64_t sumRaw = 0, sumOld = 0;
  for (int m = 0; m < DevConst.RowPerBlock; m++) {
    for (int n = 0; n < DevConst.PixelPerRow; n++) {
      uint16_t pos = (uint16_t)(2 * n + DevConst.DataPos + m * 2 * DevConst.PixelPerRow);
      uint16_t nt = drv_be16(&RAMoutput[DevConst.NumberOfBlocks][pos]);
      uint16_t nb = drv_be16(&RAMoutput[DevConst.NumberOfBlocks + 1][pos]);
      rawTop[m][n] = nt;
      rawBot[m][n] = nb;
      sumRaw += (int64_t)nt + (int64_t)nb;
      sumOld += (int64_t)eloffset_q8[m][n] + (int64_t)eloffset_q8[2 * DevConst.RowPerBlock - 1 - m][n];
    }
  }
  const int32_t N = DevConst.RowPerBlock * DevConst.PixelPerRow * 2; // 256
  if (!eloffset_inited) {
    // 首次真实 BLIND：直接初始化
    eloffset_inited = true;
    blind_conv_count = 1;
    diag_blind_alpha = 255; // α=1
    for (int m = 0; m < DevConst.RowPerBlock; m++) {
      int rowB = 2 * DevConst.RowPerBlock - 1 - m;
      for (int n = 0; n < DevConst.PixelPerRow; n++) {
        eloffset_q8[m][n] = (int32_t)rawTop[m][n] << 8;
        eloffset_q8[rowB][n] = (int32_t)rawBot[m][n] << 8;
        eloffset[m][n] = rawTop[m][n];
        eloffset[rowB][n] = rawBot[m][n];
      }
    }
    return;
  }
  blind_conv_count++;
  // 平滑系数 num/den
  int32_t num, den;
  if (blind_conv_count <= 1 + ELOFFSET_FAST_BLINDS) {
    num = 1; den = 2; diag_blind_alpha = 128;
  } else {
    int64_t meanDiffQ8 = (sumRaw << 8) / (int64_t)N - sumOld / (int64_t)N;
    if (meanDiffQ8 < 0) meanDiffQ8 = -meanDiffQ8;
    if (meanDiffQ8 >= (int64_t)ELOFFSET_DRIFT_Q8) { num = 1; den = 4; diag_blind_alpha = 64; }
    else { num = 1; den = 8; diag_blind_alpha = 32; }
  }
  for (int m = 0; m < DevConst.RowPerBlock; m++) {
    int rowB = 2 * DevConst.RowPerBlock - 1 - m;
    for (int n = 0; n < DevConst.PixelPerRow; n++) {
      int32_t tgtT = (int32_t)rawTop[m][n] << 8;
      int32_t curT = eloffset_q8[m][n];
      int32_t dT = tgtT - curT;
      int32_t st = (dT >= 0) ? ((dT * num + den / 2) / den) : -(((-dT) * num + den / 2) / den);
      int32_t qT = curT + st;
      if (qT < 0) qT = 0;
      if (qT > (65535 << 8)) qT = 65535 << 8;
      eloffset_q8[m][n] = qT;
      int32_t iT = (qT + 128) >> 8;
      if (iT < 0) iT = 0;
      if (iT > 65535) iT = 65535;
      eloffset[m][n] = (uint16_t)iT;

      int32_t tgtB = (int32_t)rawBot[m][n] << 8;
      int32_t curB = eloffset_q8[rowB][n];
      int32_t dB = tgtB - curB;
      int32_t sb = (dB >= 0) ? ((dB * num + den / 2) / den) : -(((-dB) * num + den / 2) / den);
      int32_t qB = curB + sb;
      if (qB < 0) qB = 0;
      if (qB > (65535 << 8)) qB = 65535 << 8;
      eloffset_q8[rowB][n] = qB;
      int32_t iB = (qB + 128) >> 8;
      if (iB < 0) iB = 0;
      if (iB > 65535) iB = 65535;
      eloffset[rowB][n] = (uint16_t)iB;
    }
  }
}

// ---------------------------------------------------------------------------
// 原始数据整理：把 8 个 258 字节半区还原到 32x32 raw，并更新 PTAT/VDD 均值
//   top:    block i -> rows m + i*4
//   bottom: block i (slots 9-i) -> rows 31 - m - i*4
// ---------------------------------------------------------------------------
bool sort_data_channel(bool is_vdd){
  for (int m = 0; m < DevConst.RowPerBlock; m++) {
    for (int n = 0; n < DevConst.PixelPerRow; n++) {
      uint16_t pos = (uint16_t)(2 * n + DevConst.DataPos + m * 2 * DevConst.PixelPerRow);
      for (int i = 0; i < DevConst.NumberOfBlocks; i++) {
        data_pixel[m + i * DevConst.RowPerBlock][n] =
          (unsigned short)(((unsigned short)RAMoutput[i][pos] << 8) | RAMoutput[i][pos + 1]);
        int bs = 2 * DevConst.NumberOfBlocks + 2 - i - 1; // 9 - i
        data_pixel[DevConst.PixelPerColumn - 1 - m - i * DevConst.RowPerBlock][n] =
          (unsigned short)(((unsigned short)RAMoutput[bs][pos] << 8) | RAMoutput[bs][pos + 1]);
      }
    }
  }

  // ---- 8 个半区的 PTAT / VDD 特殊字：合法性校验 + 平均 ----
  // v6.5：拒绝 0 / 0xFFFF 异常字、离散度过大、相对历史趋势跳变过大的采样；
  //       未填满 10 个样本窗口时使用已有样本的平均值（不再用最新单次采样造成开机跳变）
  int off = is_vdd ? DevConst.VDDPos : DevConst.PTATPos;
  uint16_t sp[8];
  for (int i = 0; i < DevConst.NumberOfBlocks; i++) {
    sp[i] = drv_be16(&RAMoutput[i][off]);
    sp[DevConst.NumberOfBlocks + i] = drv_be16(&RAMoutput[2 * DevConst.NumberOfBlocks - i + 1][off]);
  }
  bool ok = true;
  uint32_t sum = 0;
  uint16_t mn = 0xFFFF, mx = 0;
  for (int i = 0; i < 8; i++) {
    if (sp[i] == 0 || sp[i] == 0xFFFF) ok = false;
    if (sp[i] < mn) mn = sp[i];
    if (sp[i] > mx) mx = sp[i];
    sum += sp[i];
  }
  uint16_t avg = (uint16_t)((sum + 4u) / 8u);
  // 同一帧 8 个特殊字离散度检查（允许 <= max(64, mean/16)）
  uint32_t dispLim = (uint32_t)avg >> 4;
  if (dispLim < 64) dispLim = 64;
  if ((uint32_t)(mx - mn) > dispLim) ok = false;
  // 相对历史趋势的异常跳变检查（已有历史时）
  uint16_t hist = is_vdd ? vdd_av_uint16 : ptat_av_uint16;
  bool haveHist = is_vdd ? have_vdd : have_ptat;
  if (ok && haveHist) {
    uint16_t diff = (avg > hist) ? (uint16_t)(avg - hist) : (uint16_t)(hist - avg);
    uint32_t jumpLim = (uint32_t)hist >> 3; // 12.5%
    if (jumpLim < 256) jumpLim = 256;
    if ((uint32_t)diff > jumpLim) ok = false;
  }
  if (!ok) return false;

  if (!is_vdd) {
    ptat_buffer[ptat_i++] = avg;
    if (ptat_i == PTAT_BUFFER_SIZE) { use_ptat_buffer = 1; ptat_i = 0; }
    int n = use_ptat_buffer ? PTAT_BUFFER_SIZE : (int)ptat_i;
    if (n < 1) n = 1;
    uint32_t s = 0;
    for (int i = 0; i < n; i++) s += ptat_buffer[i];
    uint16_t smooth = (uint16_t)((s + (uint32_t)n / 2u) / (uint32_t)n);
    ptat_av_uint16 = smooth;
    diag_ptat = ptat_av_uint16;
    Ta_calc_tmp = (float)ptat_av_uint16 * ptatgr_float + ptatoff_float;
    if (Ta_calc_tmp < 0.0f) Ta_calc_tmp = 0.0f;
    if (Ta_calc_tmp > 65535.0f) Ta_calc_tmp = 65535.0f;
    Ta = (uint16_t)(Ta_calc_tmp + 0.5f);
    diag_Ta = Ta;
    have_ptat = true;
  } else {
    vdd_buffer[vdd_i++] = avg;
    if (vdd_i == VDD_BUFFER_SIZE) { use_vdd_buffer = 1; vdd_i = 0; }
    int n = use_vdd_buffer ? VDD_BUFFER_SIZE : (int)vdd_i;
    if (n < 1) n = 1;
    uint32_t s = 0;
    for (int i = 0; i < n; i++) s += vdd_buffer[i];
    uint16_t smooth = (uint16_t)((s + (uint32_t)n / 2u) / (uint32_t)n);
    vdd_av_uint16 = smooth;
    diag_vdd = vdd_av_uint16;
    have_vdd = true;
  }
  return true;
}

// ---------------------------------------------------------------------------
// 温度查找表纯函数（可在主机测试中独立验证边界与公式）
// ---------------------------------------------------------------------------
// 环境温度 -> 查找表列号与行内权重（100 制）；Ta 超出 XTATemps 首末节点时 ta_ok=false
inline void temp_lut_column(uint16_t ta, int* out_col, int* out_dt, bool* out_ok){
  bool ok = (ta >= XTATemps[0] && ta <= XTATemps[NROFTAELEMENTS - 1]);
  int col = 0, dt = 0;
  if (ta <= XTATemps[0]) {
    col = 0; dt = 0;
  } else if (ta >= XTATemps[NROFTAELEMENTS - 1]) {
    col = NROFTAELEMENTS - 2; dt = TAEQUIDISTANCE;   // 最后节点用倒数第二区间、权重 100
  } else {
    for (int i = 0; i < NROFTAELEMENTS - 1; i++) {
      if (ta >= XTATemps[i] && ta < XTATemps[i + 1]) { col = i; break; }
    }
    dt = (int)ta - (int)XTATemps[col];
    if (dt < 0) dt = 0;
    if (dt > TAEQUIDISTANCE) dt = TAEQUIDISTANCE;
  }
  *out_col = col; *out_dt = dt; *out_ok = ok;
}

// ADC(Q4, 含 TABLEOFFSET*16) -> Q8 温度。超范围/无效零节点时 *invalid=true，仍返回钳制值
inline int32_t temp_lut_eval(int64_t ad16, int col, int dt, bool* out_invalid){
  const int64_t adMax = (int64_t)(NROFADELEMENTS - 1) * (int64_t)ADEQUIDISTANCE * 16;
  bool invalid = false;
  if (ad16 < 0 || ad16 > adMax) invalid = true;
  int64_t adc = ad16;
  if (adc < 0) adc = 0;
  if (adc > adMax) adc = adMax;
  // ad16 为 Q4 坐标：每个 LUT 行 = ADEQUIDISTANCE*16 = 64*16 = 1024 (>>10)
  int row = (int)(adc >> 10);
  if (row > NROFADELEMENTS - 2) row = NROFADELEMENTS - 2; // 最大 1593
  int f = (int)(adc - ((int64_t)row << 10));              // 行内分数 0..1024
  int32_t t00 = (int32_t)TempTable[row][col];
  int32_t t01 = (int32_t)TempTable[row][col + 1];
  int32_t t10 = (int32_t)TempTable[row + 1][col];
  int32_t t11 = (int32_t)TempTable[row + 1][col + 1];
  if (t00 == 0 || t01 == 0 || t10 == 0 || t11 == 0) invalid = true; // LUT 边缘无效零节点
  // v6.4: 32 位无符号求值（TempTable 最大 20130 -> top*(1024-f)+bot*f <= 20130*100*1024 < 2^32）
  uint32_t top = (uint32_t)t00 * (uint32_t)(100 - dt) + (uint32_t)t01 * (uint32_t)dt;
  uint32_t bot = (uint32_t)t10 * (uint32_t)(100 - dt) + (uint32_t)t11 * (uint32_t)dt;
  uint32_t q8u = (top * (uint32_t)(1024 - f) + bot * (uint32_t)f + 200u) / 400u;
  int64_t q8 = (int64_t)q8u + (int64_t)globaloff * 256;
  if (q8 < 0) q8 = 0;
  if (q8 > 0x3FFFFFFF) q8 = 0x3FFFFFFF;
  if (out_invalid) *out_invalid = invalid;
  return (int32_t)q8;
}

// VDD 参考：先乘后除，避免斜率 <1 时整除截断为 0
inline int32_t vdd_ref_calc(uint16_t ptat_av, uint16_t vddth1_, uint16_t vddth2_, uint16_t ptatth1_, uint16_t ptatth2_){
  int64_t ptat_delta = (int64_t)(int32_t)ptatth2_ - (int64_t)(int32_t)ptatth1_;
  if (ptat_delta == 0) return 0;
  return (int32_t)(((int64_t)((int32_t)vddth2_ - (int32_t)vddth1_) *
                    ((int32_t)ptat_av - (int32_t)ptatth1_)) / ptat_delta);
}

// ---------------------------------------------------------------------------
// 温度计算（真实测温链核心）
// ---------------------------------------------------------------------------
void calculate_pixel_temp_into_frame(ThermalFrame* fr){
  memset(fr->clippedCols, 0, sizeof(fr->clippedCols));
  fr->clipped = 0;
  fr->roiClipped = 0;

  // ---- 环境温度列坐标（限制在 XTATemps 首末节点间） ----
  bool ta_ok = false;
  int col = 0, dt = 0;
  temp_lut_column(Ta, &col, &dt, &ta_ok);

  // ---- 标定可信标志 ----
  uint8_t reason = 0;
  if (tablenumber != TABLENUMBER) reason |= 1;
  if (!ta_ok) reason |= 2;
  fr->calibrated = (reason == 0) ? 1 : 0;
  fr->calReason = reason;
  diag_cal_reason = reason;
  diag_table_match = (tablenumber == TABLENUMBER);

  // ---- VDD 参考与偏移（先乘后除，避免斜率<1时整除截断为 0） ----
  int32_t vdd_ref = vdd_ref_calc(ptat_av_uint16, vddth1, vddth2, ptatth1, ptatth2);
  int32_t dv = (int32_t)vdd_av_uint16 - (int32_t)vddth1 - vdd_ref;
  // 8x32 预计算：VDD 梯度和电偏置只与 (row&3)+ (row>=16?4:0) 组合有关
  // v6.4: 除数为 2 的幂（vddscgrad/vddscoff 已校验 <=30），用符号-幅值移位精确替代
  //       int64 除法（保留 int64 乘法，避免每帧 256 次 64 位除法辅助调用）
  int32_t vddCorr[ROW_PER_BLOCK * 2][PIXEL_PER_ROW];
  for (int r = 0; r < ROW_PER_BLOCK * 2; r++) {
    for (int n = 0; n < PIXEL_PER_ROW; n++) {
      int32_t prod = (int32_t)vddcompgrad[r][n] * (int32_t)ptat_av_uint16; // int16*uint16 必在 int32 内
      int32_t qg = (prod >= 0) ? (prod >> vddscgrad) : -(((-prod) >> vddscgrad));
      int64_t gradTerm = (int64_t)qg + (int64_t)(int32_t)vddcompoff[r][n];
      int64_t num = gradTerm * (int64_t)dv;
      int32_t qv = (num >= 0) ? (int32_t)(num >> vddscoff) : -(int32_t)((-num) >> vddscoff);
      vddCorr[r][n] = qv;
    }
  }

  const int32_t gdiv = (int32_t)gradscale_div;
  for (int m = 0; m < PIXEL_PER_COLUMN; m++) {
    int row8 = (m & 3) + (m >= 16 ? 4 : 0);
    for (int n = 0; n < PIXEL_PER_ROW; n++) {
      int64_t signal = (int64_t)data_pixel[m][n];
      // 热漂移 + 热偏置：int16*ptat 的乘积必在 int32 范围内，与原 64 位除法逐位一致
      int32_t th = ((int32_t)thgrad[m][n] * (int32_t)ptat_av_uint16) / gdiv;
      signal -= (int64_t)th;
      signal -= (int64_t)(int32_t)thoffset[m][n];
      // 电偏置
      signal -= (int64_t)eloffset[row8][n];
      // VDD 补偿
      signal -= (int64_t)vddCorr[row8][n];

      // 灵敏度归一化 + 表偏移（Q4 坐标）：
      // 常规范围走 32 位精确分解（每像元 1 次 32 位硬件除法，与 64 位公式逐位相同），
      // 超出安全范围回退 64 位公式（不额外占用 12KB RAM 预计算表）
      int idx = m * PIXEL_PER_ROW + n;
      uint32_t pc = pixc_static[idx];
      int64_t ad16;
      bool done32 = false;
      if (signal >= -2000000000LL && signal <= 2000000000LL && pc != 0) {
        const uint32_t K = (uint32_t)16u * (uint32_t)PCSCALEVAL; // 1,600,000,000
        uint32_t aa = K / pc;              // 32 位硬件除法
        uint32_t rr_u = K - aa * pc;       // K % pc
        int32_t rr = (int32_t)rr_u;
        if (rr_u > (pc >> 1)) { aa += 1; rr = (int32_t)(rr_u - pc); } // 平衡余数 |rr| <= pc/2
        int32_t sig = (int32_t)signal;
        uint32_t mag = (uint32_t)(sig < 0 ? -sig : sig);
        uint32_t ar = (uint32_t)(rr < 0 ? -rr : rr);
        // 安全条件：mag*(aa+1) <= INT32_MAX 且 mag*|rr| <= UINT32_MAX
        if (mag <= (uint32_t)0x7FFFFFFF / (aa + 1u) &&
            (ar == 0 || mag <= (uint32_t)0xFFFFFFFFu / ar)) {
          // 按 |signal| 做无符号分解（与 C 截断方向一致）：
          //   rr>=0: floor(mag*K/pc) = mag*aa + floor(mag*rr/pc)
          //   rr<0 : floor(mag*K/pc) = mag*aa - ceil(mag*|rr|/pc)
          uint32_t qmag = mag * aa;
          if (ar != 0 && mag != 0) {
            uint32_t prod = mag * ar; // 无符号 32 位乘积（上面已保证不溢出）
            uint32_t u = prod / pc;
            if (rr > 0) {
              qmag += u;
            } else {
              if (prod - u * pc != 0) u++; // ceil
              qmag -= u;
            }
          }
          int32_t q = (sig < 0) ? -(int32_t)qmag : (int32_t)qmag;
          ad16 = (int64_t)q + (int64_t)TABLEOFFSET * 16;
          done32 = true;
        }
      }
      if (!done32) {
        int64_t num = signal * 16 * (int64_t)PCSCALEVAL;
        ad16 = num / (int64_t)pc + (int64_t)TABLEOFFSET * 16;
      }

      bool invalid = false;
      int32_t q8 = temp_lut_eval(ad16, col, dt, &invalid);
      fr->q8[m][n] = (int32_t)q8;
      if (invalid) {
        fr->clippedCols[m] |= (1u << n);
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Q8 坏点修复：在温度场上用原厂 8 邻域掩码平均，排除越界/其它坏点/不可信结果
// ---------------------------------------------------------------------------
void repair_dead_pixels(ThermalFrame* fr){
  if (nrofdefpix == 0) return;
  uint32_t deadMask[32];
  memset(deadMask, 0, sizeof(deadMask));
  for (int i = 0; i < nrofdefpix; i++) {
    uint16_t a = deadpixadr[i];
    deadMask[a >> 5] |= (1u << (a & 31));
  }
  for (int i = 0; i < nrofdefpix; i++) {
    uint16_t a = deadpixadr[i];
    int y = a / PIXEL_PER_ROW;
    int x = a % PIXEL_PER_ROW;
    bool topHalf = (a < (NUMBER_OF_PIXEL / 2));
    uint8_t mask = deadpixmask[i];
    int64_t sum = 0;
    int cnt = 0;
    for (int bit = 0; bit < 8; bit++) {
      if (((mask >> bit) & 1) == 0) continue;
      // 原厂位序：0:(-1,0) 1:(-1,+1) 2:(0,+1) 3:(+1,+1) 4:(+1,0) 5:(+1,-1) 6:(0,-1) 7:(-1,-1)
      // 下半区垂直方向相反
      int dy, dx;
      switch (bit) {
        case 0: dy = -1; dx =  0; break;
        case 1: dy = -1; dx =  1; break;
        case 2: dy =  0; dx =  1; break;
        case 3: dy =  1; dx =  1; break;
        case 4: dy =  1; dx =  0; break;
        case 5: dy =  1; dx = -1; break;
        case 6: dy =  0; dx = -1; break;
        default: dy = -1; dx = -1; break;
      }
      if (!topHalf) dy = -dy;
      int yy = y + dy, xx = x + dx;
      if (yy < 0 || yy > 31 || xx < 0 || xx > 31) continue;
      if ((deadMask[yy] >> xx) & 1u) continue;                 // 排除其它已知坏点
      if (((fr->clippedCols[yy] >> xx) & 1u) != 0) continue;   // 排除不可信邻域
      sum += fr->q8[yy][xx];
      cnt++;
    }
    if (cnt > 0) {
      int64_t avg = (sum >= 0) ? ((sum + cnt / 2) / cnt) : -(((-sum) + cnt / 2) / cnt);
      fr->q8[y][x] = (int32_t)avg;
      fr->clippedCols[y] &= ~(1u << x); // 由可信邻居修复，结果可信
    } else {
      fr->clippedCols[y] |= (1u << x);  // 无有效邻居：不伪造正常测量值
    }
  }
}

// ---------------------------------------------------------------------------
// 统计：ROI y=3..29, x=3..29 共 729 像元；一次循环同时得到 min/max/位置/sum
// ---------------------------------------------------------------------------
void compute_stats(ThermalFrame* fr){
  int32_t mn = fr->q8[3][3];
  int32_t mx = fr->q8[3][3];
  int pr = 3, pc = 3;
  int64_t sum = 0;
  for (int y = 3; y <= 29; y++) {
    for (int x = 3; x <= 29; x++) {
      int32_t v = fr->q8[y][x];
      if (v < mn) mn = v;
      if (v > mx) { mx = v; pr = y; pc = x; }
      sum += (int64_t)v;
    }
  }
  fr->low  = mn;
  fr->high = mx;
  fr->mean = (int32_t)((sum + 364) / 729);
  fr->peakRow = (uint8_t)pr;
  fr->peakCol = (uint8_t)pc;

  uint16_t cnt = 0;
  bool roiClip = false;
  for (int y = 0; y < 32; y++) {
    uint32_t bits = fr->clippedCols[y];
    cnt += (uint16_t)__builtin_popcount(bits);
    if (y >= 3 && y <= 29) {
      uint32_t roiBits = bits & 0x1FFFFFFEu; // bit 1..30 覆盖 x=3..29? 3..29 -> mask bits 3..29
      roiBits = bits & (((1u << 30) - 1u) & ~((1u << 3) - 1u));
      if (roiBits) roiClip = true;
    }
  }
  fr->clipped = cnt;
  fr->roiClipped = roiClip ? 1 : 0;
}

// ---------------------------------------------------------------------------
// 错误处理与发布
// ---------------------------------------------------------------------------
bool publish_current_frame(uint32_t sample_ms){
  // v6.5: 使用真实采样时刻（最后一块读完时）而不是计算完成后的发布时间
  uint32_t now = sample_ms;
  ThermalFrame* latest = nullptr;
  frame_bus_publish(now, &latest);
  if (!latest) return false;
  diag_clipped = latest->clipped;
  diag_frame_valid = frame_hta_valid(latest);
  diag_status = statusreg;
  acq_err_consec = 0;   // v6.5: 完整帧发布成功才清零“连续错误”计数（累计错误见 diag_read_err）

  static uint32_t last_pub_ms = 0;
  static bool have_last = false;
  diag_dt_ms = have_last ? (uint32_t)(now - last_pub_ms) : 0;
  last_pub_ms = now;
  have_last = true;

  // FPS 统计窗口 >= 2000ms
  static uint32_t win_start = 0;
  static uint32_t win_cnt = 0;
  if (win_start == 0) win_start = now;
  win_cnt++;
  uint32_t win = (uint32_t)(now - win_start);
  if (win >= 2000) {
    diag_fps_x10 = (uint32_t)((uint64_t)win_cnt * 10000ULL / (uint64_t)win);
    win_start = now;
    win_cnt = 0;
  }
  return true;
}

void acq_error(uint8_t code){
  (void)code;
  diag_read_err++;
  acq_err_consec++;
  // 清除未完成 PTAT/VDD 历史，重新进入 BLIND 采集
  have_ptat = false; have_vdd = false;
  ptat_i = 0; use_ptat_buffer = 0;
  vdd_i = 0; use_vdd_buffer = 0;
  blind_pending = true;
  cur_block = 0;
  img_vdd = false;
  images_done = 0;
  uint32_t backoff = (acq_err_consec >= 3) ? 100 : 5;
  if (acq_err_consec >= 3) { acq_need_trim = true; acq_err_consec = 0; }
  acq_retry_at = millis() + backoff;
  acq_state = ACQ_RETRY;
}

// 传感器 Wire 超时检查：清标志并重新初始化总线
bool sensor_check_timeout(){
  if (!Wire.getTimeoutFlag()) return false;
  Wire.clearTimeoutFlag();
  Wire.end();
  Wire.setSDA(MLX_SDA);
  Wire.setSCL(MLX_SCL);
  Wire.setClock(CLOCK_SENSOR);
  Wire.begin();
  Wire.setTimeout(25, true);
  return true;
}

// 发起一次转换（写配置寄存器）并进入等待状态
bool issue_conversion(bool blind, uint8_t block){
  sensor_check_timeout();
  cur_blind = blind;
  cur_block = (uint8_t)(block & 3);
  cur_vdd = blind ? false : img_vdd;
  uint8_t cfg = blind ? 0x0B : (uint8_t)(0x09 | ((cur_block & 3) << 4) | (cur_vdd ? 0x04 : 0));
  if (!write_sensor_byte(SENSOR_ADDRESS, CONFIGURATION_REGISTER, cfg)) {
    acq_error(1);
    return false;
  }
  acq_conv_us = sensor_conv_us();
  uint64_t wait = (uint64_t)acq_conv_us * 3ULL / 4ULL;
  if (wait > 10000ULL) wait = 10000ULL;
  acq_wait_us = (uint32_t)wait;
  uint64_t tmo = 150000ULL + 2ULL * (uint64_t)acq_conv_us;
  acq_timeout_us = (tmo > 0x7FFFFFFFULL) ? 0x7FFFFFFFUL : (uint32_t)tmo;
  acq_t_start = micros();
  acq_t_poll = acq_t_start - 500u; // 等待阶段结束后立即进行第一次状态读取
  // 每幅完整图像（PTAT 或 VDD）第一块开始时记录帧起始时间，用于整帧最大采集跨度检查
  if (!blind && (block & 3) == 0) acq_frame_t0 = acq_t_start;
  acq_state = ACQ_WAIT;
  return true;
}

// 整帧最大允许采集跨度：4 个块转换 + 1 个转换余量 + 200ms（超过则整幅帧丢弃）
uint32_t acq_frame_max_span_us(){
  uint64_t span = 5ULL * (uint64_t)sensor_conv_us() + 200000ULL;
  if (span > 0x7FFFFFFFULL) span = 0x7FFFFFFFULL;
  return (uint32_t)span;
}

// 必须在写入首个 TRIM 之后调用：重置状态并从首次真实 BLIND 转换开始
void sensor_start_acquisition(){
  acq_ready = true;
  cur_blind = false; cur_vdd = false; cur_block = 0;
  img_vdd = false;        // 首次正常图像 = PTAT
  blind_pending = true;
  have_ptat = false; have_vdd = false;
  images_done = 0;
  ptat_i = 0; use_ptat_buffer = 0;
  vdd_i = 0; use_vdd_buffer = 0;
  memset(eloffset, 0, sizeof(eloffset));
  memset(eloffset_q8, 0, sizeof(eloffset_q8));
  eloffset_inited = false;
  blind_conv_count = 0;   // 电偏置滤波从首次 BLIND 重新计数
  diag_blind_alpha = 0;
  memset(ptat_buffer, 0, sizeof(ptat_buffer));
  memset(vdd_buffer, 0, sizeof(vdd_buffer));
  acq_err_consec = 0; acq_need_trim = false;
  acq_state = ACQ_IDLE;
  diag_Ta = 0; diag_ptat = 0; diag_vdd = 0;
  issue_conversion(true, 0); // 首次真实 BLIND 转换
}

// ---------------------------------------------------------------------------
// 非阻塞采集主循环：仅当成功发布一幅完整有效测量帧时返回 true
// ---------------------------------------------------------------------------
bool sensor_loop(){
  if (!acq_ready) return false;

  if (acq_state == ACQ_RETRY) {
    if ((int32_t)(millis() - acq_retry_at) < 0) { delay(1); return false; }
    if (acq_need_trim) {
      acq_need_trim = false;
      if (!write_calibration_settings_to_sensor()) {
        diag_trim_err++;
        acq_need_trim = true;
        acq_retry_at = millis() + 100;
        return false;
      }
    }
    issue_conversion(true, 0);
    return false;
  }
  if (acq_state == ACQ_IDLE) return false;

  if (acq_state == ACQ_WAIT) {
    uint32_t now = micros();
    uint32_t el = (uint32_t)(now - acq_t_start);
    if (el < acq_wait_us) {
      uint32_t rem = acq_wait_us - el;
      if (rem > 1500u) delay(1);
      else delayMicroseconds(100);
      return false;
    }
    acq_state = ACQ_POLL;
    // 落入轮询阶段
  }

  if (acq_state == ACQ_POLL) {
    uint32_t now = micros();
    uint32_t since = (uint32_t)(now - acq_t_poll);
    if (since < 500u) {
      uint32_t rem = 500u - since;
      if (rem > 1500u) delay(1);
      else delayMicroseconds(100);
      return false;
    }
    acq_t_poll = now;

    uint8_t st = 0;
    if (!read_sensor_register(STATUS_REGISTER, &st, 1)) {
      if (sensor_check_timeout()) { /* 已恢复总线 */ }
      acq_error(2);
      return false;
    }
    statusreg = st;
    diag_status = st;

    // v6.5: 无论 EOC 是否已置位，先检查本次转换是否超过截止时间
    //（CPU 被串口/其它操作阻塞后重新读取时 EOC 已完成，也不能把跨越大半秒的旧样本当新帧）
    if ((uint32_t)(now - acq_t_start) > acq_timeout_us) {
      acq_error(3);
      return false;
    }
    if ((st & 0x01) == 0) return false; // EOC 未置位：继续轮询

    // EOC 已置位：校验状态位 bit1(BLIND) / bit2(VDD) / bit4-5(Block)
    uint8_t expect = cur_blind ? 0x02 : (uint8_t)(((cur_block & 3) << 4) | (cur_vdd ? 0x04 : 0));
    if ((st & 0x36) != expect) {
      acq_error(4);
      return false;
    }

    // 读取上下半区（每个半区 258 字节，严格检查长度）
    uint8_t topSlot = cur_blind ? (uint8_t)DevConst.NumberOfBlocks : cur_block;
    uint8_t botSlot = cur_blind ? (uint8_t)(DevConst.NumberOfBlocks + 1)
                                : (uint8_t)(2 * DevConst.NumberOfBlocks + 1 - cur_block); // 9 - block
    if (!read_sensor_register(TOP_HALF, RAMoutput[topSlot], BLOCK_LENGTH)) {
      if (sensor_check_timeout()) {}
      acq_error(5);
      return false;
    }
    if (!read_sensor_register(BOTTOM_HALF, RAMoutput[botSlot], BLOCK_LENGTH)) {
      if (sensor_check_timeout()) {}
      acq_error(6);
      return false;
    }
    // 一次完整的块转换/读取成功（连续错误计数只在完整帧发布成功时清零，见 publish_current_frame）

    // ---- BLIND 转换完成 ----
    if (cur_blind) {
      apply_blind_offsets();
      blind_pending = false;
      // 先启动下一幅图像 block0（正常图像，类型由 img_vdd 决定）
      issue_conversion(false, 0);
      return false;
    }

    // ---- 正常图像的 block 0..2：继续下一块 ----
    if (cur_block < (uint8_t)(DevConst.NumberOfBlocks - 1)) {
      issue_conversion(false, (uint8_t)(cur_block + 1));
      return false;
    }

    // ---- block 3 读完：一幅完整图像（PTAT 或 VDD）结束 ----
    bool finished_vdd = cur_vdd;
    uint32_t sample_ms = millis(); // v6.5: 真实采样完成时刻（最后一块读完）
    // 整帧最大采集跨度检查：跨度过大（CPU 阻塞/总线异常恢复）直接丢弃整幅帧
    if ((uint32_t)(micros() - acq_frame_t0) > acq_frame_max_span_us()) {
      acq_error(9);
      return false;
    }
    // 特殊字合法性校验 + 整理到 data_pixel（失败则作为采集错误重试，不更新 PTAT/VDD）
    bool sortOk = sort_data_channel(finished_vdd);
    if (!sortOk) {
      acq_error(finished_vdd ? 8 : 7);
      return false;
    }
    images_done++;
    bool next_blind = ((images_done % READ_ELOFFSET_EVERYX) == 0);
    img_vdd = !finished_vdd;   // 后续正常图像类型交替
    // 关键并行优化：先启动下一次 ADC 转换，再对当前完整帧做整理/计算/发布
    bool started;
    if (next_blind) {
      blind_pending = true;
      started = issue_conversion(true, 0);
    } else {
      started = issue_conversion(false, 0);
    }
    if (!started) return false; // issue_conversion 内已 acq_error

    // ---- 计算当前完整图像 ----
    uint32_t t0 = micros();
    bool published = false;
    if (have_ptat && have_vdd) {
      ThermalFrame* fr = frame_bus_writing();
      calculate_pixel_temp_into_frame(fr);
      repair_dead_pixels(fr);
      compute_stats(fr);
      fr->reserved = 0;
      published = publish_current_frame(sample_ms);
    }
    diag_calc_us = (uint32_t)(micros() - t0);
    return published;
  }
  return false;
}

#endif // HEIMANN_DRIVER_HPP
