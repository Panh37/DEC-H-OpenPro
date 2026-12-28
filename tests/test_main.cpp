// ============================================================================
// DEC-H OpenPro v6.3 离线回归测试（主机模拟，不污染固件工程）
// 编译：
//   g++ -std=c++17 -O2 -DHOST_SIM -I stubs -I ../fw_source/main/src \
//       -I ../fw_source/main/src/probe test_main.cpp -o test_main.exe
// ============================================================================
#include <windows.h>
#include "Arduino.h"
#include "comm_bus.h"
#include "thermal_algo.h"
#include "hta1.h"
#include "probe/heimann_driver.hpp"

#include <string>
#include <vector>
#include <algorithm>

uint64_t g_mock_time_us = 0;

static int g_pass = 0, g_fail = 0;
static const char* g_cur = "";
#define CHECK(cond) do{ if (cond) { g_pass++; } else { g_fail++; printf("  [FAIL] %s (line %d): %s\n", g_cur, __LINE__, #cond); } }while(0)
#define CHECK_INT(a,b) do{ long long _a=(long long)(a), _b=(long long)(b); if (_a==_b) { g_pass++; } else { g_fail++; printf("  [FAIL] %s (line %d): %s=%lld  %s=%lld\n", g_cur, __LINE__, #a, _a, #b, _b); } }while(0)
#define CHECK_NEAR(a,b,tol) do{ double _a=(double)(a), _b=(double)(b); if (fabs(_a-_b)<=(double)(tol)) { g_pass++; } else { g_fail++; printf("  [FAIL] %s (line %d): %s=%.6f  %s=%.6f tol=%.6f\n", g_cur, __LINE__, #a, _a, #b, _b, (double)(tol)); } }while(0)

// ---------------------------------------------------------------------------
// 随机数与工具
// ---------------------------------------------------------------------------
static uint32_t g_rng = 1;
static uint32_t rnd(){ g_rng = g_rng * 1664525u + 1013904223u; return g_rng; }
static int rnd_int(int lo, int hi){ return lo + (int)(rnd() % (uint32_t)(hi - lo + 1)); }
static float rnd_f(){ return (float)(rnd() >> 8) * (1.0f / 16777216.0f); }

// ---------------------------------------------------------------------------
// 全局复位
// ---------------------------------------------------------------------------
static void reset_all(){
    g_mock_time_us = 100000;
    memset(&g_bus, 0, sizeof(g_bus));
    g_bus.mock_conv_us = 2000;

    memset(g_frames, 0, sizeof(g_frames));
    g_fb_writing = &g_frames[0];
    g_fb_pending = &g_frames[1];
    g_fb_view    = &g_frames[2];
    g_fb_latest  = nullptr;
    g_fb_has_new = false;
    g_fb_next_seq = 0; g_fb_pub_seq = 0; g_fb_replaced = 0; g_fb_inited = true;
    g_ui_cmd.type = 0; g_ui_cmd.arg = 0; g_ui_cmd.pending = 0; g_ui_cmd.seq = 0; g_ui_cmd.doneSeq = 0;
    memset(&g_ui_status, 0, sizeof(g_ui_status));

    acq_ready = false; acq_state = ACQ_IDLE;
    cur_blind = false; cur_vdd = false; cur_block = 0;
    img_vdd = false; blind_pending = true;
    have_ptat = false; have_vdd = false; images_done = 0;
    acq_err_consec = 0; acq_need_trim = false;
    acq_conv_us = acq_wait_us = acq_timeout_us = 0;
    acq_t_start = acq_t_poll = acq_retry_at = 0;
    ptat_i = 0; use_ptat_buffer = 0; vdd_i = 0; use_vdd_buffer = 0;
    ptat_av_uint16 = vdd_av_uint16 = Ta = 0; statusreg = 0;
    nrofdefpix = 0; id = 0; tablenumber = 0;
    gradscale_div = vddscgrad_div = vddscoff_div = 1;
    memset(RAMoutput, 0, sizeof(RAMoutput));
    memset(data_pixel, 0, sizeof(data_pixel));
    memset(eloffset, 0, sizeof(eloffset));
    memset(pixc_static, 0, sizeof(pixc_static));
    memset(thgrad, 0, sizeof(thgrad));
    memset(thoffset, 0, sizeof(thoffset));
    memset(vddcompgrad, 0, sizeof(vddcompgrad));
    memset(vddcompoff, 0, sizeof(vddcompoff));
    memset(deadpixadr, 0, sizeof(deadpixadr));
    memset(deadpixmask, 0, sizeof(deadpixmask));
    diag_boot_stage = 0; diag_boot_t0 = 0; diag_boot_probe_tries = 0;
    diag_boot_ms_probe = diag_boot_ms_eeprom = diag_boot_ms_config = diag_boot_ms_ready = 0;
    diag_boot_warm = 0; diag_boot_retry = 0; diag_boot_retry_kind = 0;
    diag_sensor_ok = false; diag_sensor_id = 0; diag_sensor_tbl = 0;
    diag_table_match = false; diag_cal_reason = 0; diag_mbit = 0; diag_clk = 0;
    diag_touch_ok = false; diag_cal_err = diag_trim_err = diag_read_err = 0;
    diag_calc_us = 0; diag_status = 0; diag_Ta = diag_ptat = diag_vdd = 0;
    diag_clipped = 0; diag_frame_valid = false; diag_dt_ms = 0; diag_fps_x10 = 0;
    flag_sensor_ok = 0;
    diag_hb_ms = 0; diag_stage = 0; diag_loops = 0; diag_reboots = 0;
    diag_last_stall_stage = 0; diag_last_stall_loops = 0;

    algo_reset();
}

// ---------------------------------------------------------------------------
// EEPROM 构造
// ---------------------------------------------------------------------------
static void ee16(int addr, uint16_t v){ g_bus.ee[addr] = (uint8_t)(v & 0xFF); g_bus.ee[addr + 1] = (uint8_t)(v >> 8); }
static void ee32(int addr, uint32_t v){ for (int i = 0; i < 4; i++) g_bus.ee[addr + i] = (uint8_t)((v >> (8 * i)) & 0xFF); }
static void eef(int addr, float f){ uint32_t u; memcpy(&u, &f, 4); ee32(addr, u); }

static void build_valid_eeprom(){
    memset(g_bus.ee, 0, sizeof(g_bus.ee));
    eef(E_PIXCMIN_1, 100000.0f);
    eef(E_PIXCMAX_1, 110000.0f);
    g_bus.ee[E_GRADSCALE] = 8;
    ee16(E_TABLENUMBER1, 113);
    g_bus.ee[E_EPSILON] = 95;
    g_bus.ee[E_MBIT_CALIB] = 4;
    g_bus.ee[E_BIAS_CALIB] = 0x40;
    g_bus.ee[E_CLK_CALIB]  = 16;
    g_bus.ee[E_BPA_CALIB]  = 0x22;
    g_bus.ee[E_PU_CALIB]   = 0x11;
    g_bus.ee[E_ARRAYTYPE]  = 0x11;
    ee16(E_VDDTH1_1, 2000);
    ee16(E_VDDTH2_1, 2600);
    eef(E_PTATGR_1, 1.0f);
    eef(E_PTATOFF_1, 0.0f);
    ee16(E_PTATTH1_1, 1500);
    ee16(E_PTATTH2_1, 2500);
    g_bus.ee[E_VDDSCGRAD] = 8;
    g_bus.ee[E_VDDSCOFF]  = 8;
    g_bus.ee[E_GLOBALOFF] = 0;
    ee16(E_GLOBALGAIN_1, 10000);
    ee32(E_ID1, 0x002911EAu);
    g_bus.ee[E_NROFDEFPIX] = 0;
    for (int r = 0; r < 32; r++)
        for (int n = 0; n < 32; n++)
            ee16(E_PIJ + r * 64 + 2 * n, 32768);
}

// ---------------------------------------------------------------------------
// 传感器块数据构造
// ---------------------------------------------------------------------------
static void sensor_clear_blocks(){
    memset(g_bus.sensor_top, 0, sizeof(g_bus.sensor_top));
    memset(g_bus.sensor_bot, 0, sizeof(g_bus.sensor_bot));
}
static void sensor_set_specials(uint16_t value){
    for (int b = 0; b < 4; b++) {
        g_bus.sensor_top[b][0] = (uint8_t)(value >> 8); g_bus.sensor_top[b][1] = (uint8_t)(value & 0xFF);
        g_bus.sensor_bot[b][0] = (uint8_t)(value >> 8); g_bus.sensor_bot[b][1] = (uint8_t)(value & 0xFF);
    }
}
static void sensor_set_pixel(int row, int col, uint16_t raw){
    int block, m, pos;
    if (row < 16) {
        block = row / 4; m = row % 4;
        pos = 2 + 2 * col + m * 2 * 32;
        g_bus.sensor_top[block][pos] = (uint8_t)(raw >> 8);
        g_bus.sensor_top[block][pos + 1] = (uint8_t)(raw & 0xFF);
    } else {
        int d = 31 - row;
        block = d / 4; m = d % 4;
        pos = 2 + 2 * col + m * 2 * 32;
        g_bus.sensor_bot[block][pos] = (uint8_t)(raw >> 8);
        g_bus.sensor_bot[block][pos + 1] = (uint8_t)(raw & 0xFF);
    }
}
static void sensor_fill(uint16_t raw){ for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) sensor_set_pixel(y, x, raw); }

static bool test_boot(uint16_t rawBase = 30, uint16_t special = 2982){
    sensor_clear_blocks();
    sensor_set_specials(special);
    sensor_fill(rawBase);
    sensor_bus_begin();
    if (!sensor_probe_once()) return false;
    if (!read_eeprom_checked()) return false;
    diag_sensor_id = id; diag_sensor_tbl = tablenumber;
    diag_table_match = (tablenumber == TABLENUMBER);
    sensor_prepare_after_eeprom();
    bool ok = write_sensor_byte(SENSOR_ADDRESS, CONFIGURATION_REGISTER, 0x01);
    if (ok) ok = write_calibration_settings_to_sensor();
    if (!ok) return false;
    sensor_start_acquisition();
    return true;
}

static bool run_until_publish(int maxIters = 20000){
    for (int i = 0; i < maxIters; i++) {
        if (sensor_loop()) return true;
    }
    return false;
}

static const char* cfg_name(uint8_t c){
    static char buf[16];
    if (c == 0x0B) return "BLIND";
    snprintf(buf, sizeof(buf), "%s%B%d", (c & 0x04) ? "VDD" : "PTAT", (c >> 4) & 3);
    return buf;
}

// ============================================================================
// 测试 1..5：EEPROM 解析、校验、行排列、坏点地址
// ============================================================================
static void test_01_eeprom_valid_invalid(){
    reset_all(); build_valid_eeprom();
    CHECK(read_eeprom_checked());
    CHECK_INT(id, 0x002911EAu);
    CHECK_INT(tablenumber, 113);
    CHECK_INT(nrofdefpix, 0);
    bool allpos = true;
    for (int i = 0; i < 1024; i++) if (pixc_static[i] == 0) allpos = false;
    CHECK(allpos);
    // PixC 中位值：Pij=32768 -> (105000)*95*10000/1e6 = 99750
    CHECK_INT(pixc_static[0], 99750);

    struct Mut { const char* name; int kind; };
    // 逐项破坏头部并检查拒绝
    for (int k = 0; k < 12; k++) {
        build_valid_eeprom();
        switch (k) {
            case 0: ee32(E_ID1, 0); break;
            case 1: ee32(E_ID1, 0xFFFFFFFFu); break;
            case 2: ee16(E_TABLENUMBER1, 0); break;
            case 3: g_bus.ee[E_NROFDEFPIX] = 6; break; // 超过 ALLOWED_DEADPIX=5
            case 4: ee16(E_PTATTH1_1, 2000); ee16(E_PTATTH2_1, 2000); break;
            case 5: g_bus.ee[E_EPSILON] = 0; break;
            case 6: ee16(E_GLOBALGAIN_1, 0); break;
            case 7: g_bus.ee[E_GRADSCALE] = 31; break;
            case 8: eef(E_PIXCMIN_1, 200000.0f); break; // min > max
            case 9: g_bus.ee[E_MBIT_CALIB] = 0xFF; g_bus.ee[E_BIAS_CALIB] = 0xFF; g_bus.ee[E_CLK_CALIB] = 0xFF; g_bus.ee[E_BPA_CALIB] = 0xFF; g_bus.ee[E_PU_CALIB] = 0xFF; break;
            case 10: eef(E_PTATGR_1, NAN); break;
            case 11: g_bus.ee[E_EPSILON] = 101; break;
        }
        bool ok = read_eeprom_checked();
        if (ok) printf("  [FAIL] invalid EEPROM case %d was accepted\n", k);
        CHECK(!ok);
    }
    // 非 113 但合法的表号：读取成功但表号不匹配（显示层禁用绝对测温）
    build_valid_eeprom(); ee16(E_TABLENUMBER1, 112);
    CHECK(read_eeprom_checked());
    CHECK_INT(tablenumber, 112);
    CHECK(tablenumber != TABLENUMBER);
}

static void test_02_eeprom_short_read(){
    reset_all(); build_valid_eeprom();
    g_bus.ee_short_once = 1;  // 头部读取少 1 字节
    CHECK(!read_eeprom_checked());
    build_valid_eeprom();
    // 让 P_ij 某一行短读：先正常读 128 字节与若干行不可控，直接构造一次后续短读（任何一次都让整体失败）
    g_bus.ee_short_once = 20;
    CHECK(!read_eeprom_checked());
}

static void test_04_deadpix_addr(){
    reset_all();
    CHECK_INT(map_deadpix_addr(0), 0);
    CHECK_INT(map_deadpix_addr(511), 511);
    CHECK_INT(map_deadpix_addr(512), 992);   // v6.3: >=512 就从 512 开始翻转（原版 >512 错误）
    CHECK_INT(map_deadpix_addr(513), 993);
    CHECK_INT(map_deadpix_addr(1023), 543);
    bool seen[1024] = {false};
    bool ok = true;
    for (int raw = 0; raw < 1024; raw++) {
        uint16_t m = map_deadpix_addr((uint16_t)raw);
        if (m >= 1024 || seen[m]) { ok = false; break; }
        seen[m] = true;
    }
    CHECK(ok);
    // 通过 EEPROM 读取 raw=512 的坏点
    build_valid_eeprom();
    g_bus.ee[E_NROFDEFPIX] = 1;
    ee16(E_DEADPIXADR, 512);
    g_bus.ee[E_DEADPIXMASK] = 0x01;
    CHECK(read_eeprom_checked());
    CHECK_INT(deadpixadr[0], 992);
    CHECK_INT(deadpixadr[0] / 32, 31);
    CHECK_INT(deadpixadr[0] % 32, 0);
}

static void test_05_eeprom_row_arrangement(){
    reset_all(); build_valid_eeprom();
    // Thgrad / ThOffset 每行模式
    for (int r = 0; r < 32; r++) {
        for (int n = 0; n < 32; n++) {
            int16_t gv = (int16_t)((r * 32 + n) - 512);
            int16_t ov = (int16_t)(1000 - (r * 32 + n));
            ee16(E_THGRAD + r * 64 + 2 * n, (uint16_t)gv);
            ee16(E_THOFFSET + r * 64 + 2 * n, (uint16_t)ov);
            uint16_t pij = (uint16_t)((r * 32 + n) * 2); // 0..2046
            ee16(E_PIJ + r * 64 + 2 * n, pij);
        }
    }
    // VDD 8 行模式
    for (int r = 0; r < 8; r++) {
        for (int n = 0; n < 32; n++) {
            int16_t gv = (int16_t)((r + 1) * 100 + n);
            int16_t ov = (int16_t)(-((r + 1) * 50 + n));
            ee16(E_VDDCOMPGRAD + r * 64 + 2 * n, (uint16_t)gv);
            ee16(E_VDDCOMPOFF + r * 64 + 2 * n, (uint16_t)ov);
        }
    }
    CHECK(read_eeprom_checked());
    bool okG = true, okO = true, okP = true, okVG = true, okVO = true;
    for (int r = 0; r < 32; r++) {
        int ar = (r < 16) ? r : (47 - r);
        for (int n = 0; n < 32; n++) {
            int16_t expG = (int16_t)((r * 32 + n) - 512);
            int16_t expO = (int16_t)(1000 - (r * 32 + n));
            if (thgrad[ar][n] != expG) okG = false;
            if (thoffset[ar][n] != expO) okO = false;
            double v = 100000.0 + (110000.0 - 100000.0) * (double)((r * 32 + n) * 2) / 65535.0;
            v = v * 95.0 * 10000.0 / 1000000.0;
            uint32_t expP = (uint32_t)(v + 0.5);
            if (pixc_static[ar * 32 + n] != expP) okP = false;
        }
    }
    for (int r = 0; r < 8; r++) {
        int ar = (r < 4) ? r : (11 - r);
        for (int n = 0; n < 32; n++) {
            if (vddcompgrad[ar][n] != (int16_t)((r + 1) * 100 + n)) okVG = false;
            if (vddcompoff[ar][n] != (int16_t)(-((r + 1) * 50 + n))) okVO = false;
        }
    }
    CHECK(okG); CHECK(okO); CHECK(okP); CHECK(okVG); CHECK(okVO);
    // 检查下半区翻转确实生效：EEPROM 行 16 -> 实际行 31；行 31 -> 实际行 16
    CHECK_INT(thgrad[31][0], (int16_t)((16 * 32 + 0) - 512));
    CHECK_INT(thgrad[16][0], (int16_t)((31 * 32 + 0) - 512));
}

// ============================================================================
// 测试 6..11：采集状态机
// ============================================================================
static void test_06_boot_sequence(){
    reset_all(); build_valid_eeprom();
    CHECK(test_boot());
    // 启动前只有一次 BLIND 配置写入
    CHECK_INT(g_bus.cfg_hist_len, 1);
    CHECK_INT(g_bus.cfg_history[0], 0x0B);
    bool pub = run_until_publish();
    CHECK(pub);
    // 发布首帧时已写入：BLIND + PTAT(4块) + VDD(4块) + 下一幅 PTAT block0
    CHECK_INT(g_bus.cfg_hist_len, 10);
    const uint8_t exp[10] = {0x0B, 0x09, 0x19, 0x29, 0x39, 0x0D, 0x1D, 0x2D, 0x3D, 0x09};
    for (int i = 0; i < 10; i++) {
        if (g_bus.cfg_history[i] != exp[i]) {
            printf("  [FAIL] boot cfg[%d]=0x%02X expected 0x%02X (%s)\n", i, g_bus.cfg_history[i], exp[i], cfg_name(exp[i]));
            g_fail++;
        } else g_pass++;
    }
    ThermalFrame* f = frame_bus_latest();
    CHECK(f != nullptr);
    if (f) {
        CHECK_INT(f->seq, 1);
        CHECK(f->calibrated == 1);
        CHECK_INT(f->clipped, 0);
        CHECK_INT(f->roiClipped, 0);
        CHECK_INT(f->low, f->high);
        CHECK_INT(f->peakRow, 3); CHECK_INT(f->peakCol, 3);
    }
}

static void test_07_blind_every_10_images(){
    reset_all(); build_valid_eeprom();
    CHECK(test_boot());
    int guard = 0;
    while (images_done < 22 && guard++ < 500000) sensor_loop();
    CHECK(images_done >= 22);
    int blinds = 0;
    int blindPos[8]; int nb = 0;
    for (int i = 0; i < g_bus.cfg_hist_len; i++) {
        if (g_bus.cfg_history[i] == 0x0B) { blinds++; if (nb < 8) blindPos[nb++] = i; }
    }
    CHECK_INT(blindPos[0], 0);
    CHECK(blindPos[1] == 41);   // 10 幅正常图像 = 40 次转换，之后插入第 2 次 BLIND
    CHECK(blindPos[2] == 82);   // 再过 10 幅图像
    // 正常图像类型严格交替
    bool alt_ok = true;
    int img = 0;
    for (int i = 1; i < 42; i++) {
        uint8_t c = g_bus.cfg_history[i];
        int blk = (c >> 4) & 3;
        if (blk == 0) {
            img++;
            bool vdd = (c & 0x04) != 0;
            bool expVdd = (img % 2 == 0);
            if (vdd != expVdd) alt_ok = false;
        }
    }
    CHECK(alt_ok);
    (void)blinds;
}

static void test_08_sensor_short_read(){
    reset_all(); build_valid_eeprom();
    CHECK(test_boot());
    uint8_t err0 = diag_read_err;
    g_bus.inject_short = true;
    g_bus.inject_short_reg = 0x0A; // TOP_HALF
    g_bus.inject_short_len = 100;
    int guard = 0;
    while (diag_read_err == err0 && guard++ < 20000) sensor_loop();
    CHECK_INT(diag_read_err, err0 + 1);
    CHECK_INT(acq_state, ACQ_RETRY);
    CHECK(!g_bus.inject_short);
    CHECK(run_until_publish());
    CHECK(diag_read_err >= err0 + 1);
}

static void test_09_wrong_block_status(){
    reset_all(); build_valid_eeprom();
    CHECK(test_boot());
    uint8_t err0 = diag_read_err;
    g_bus.override_status = true;
    g_bus.status_override_val = 0x01 | (1u << 4); // 期望 BLIND 完成 (0x02)，错误给出 block1 位
    int guard = 0;
    while (diag_read_err == err0 && guard++ < 20000) sensor_loop();
    CHECK_INT(diag_read_err, err0 + 1);
    CHECK_INT(acq_state, ACQ_RETRY);
    g_bus.override_status = false;
    CHECK(run_until_publish());
}

static void test_10_eoc_timeout_recovery(){
    reset_all(); build_valid_eeprom();
    CHECK(test_boot());
    uint8_t err0 = diag_read_err;
    g_bus.never_eoc = true;
    int guard = 0;
    while (diag_read_err == err0 && guard++ < 60000) sensor_loop();
    CHECK_INT(diag_read_err, err0 + 1);
    CHECK_INT(acq_state, ACQ_RETRY);
    g_bus.never_eoc = false;
    CHECK(run_until_publish());
}

static void test_11_micros_wrap(){
    reset_all(); build_valid_eeprom();
    CHECK(test_boot());
    // 重新在 32 位 micros 回绕前 1000us 启动采集
    g_mock_time_us = 0x100000000ULL - 1000ULL;
    sensor_start_acquisition();
    CHECK(run_until_publish(50000));
    ThermalFrame* f = frame_bus_latest();
    CHECK(f && f->seq >= 1);
    CHECK_INT(diag_read_err, 0);
}

static void test_12_raw_row_col_mapping(){
    reset_all(); sensor_clear_blocks();
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++)
            sensor_set_pixel(y, x, (uint16_t)(100 + y * 7 + x));
    for (int b = 0; b < 4; b++) {
        memcpy(RAMoutput[b], g_bus.sensor_top[b], 258);
        memcpy(RAMoutput[9 - b], g_bus.sensor_bot[b], 258);
    }
    ptat_i = 0; use_ptat_buffer = 0;
    sort_data_channel(false);
    bool ok = true;
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++)
            if (data_pixel[y][x] != (uint16_t)(100 + y * 7 + x)) { ok = false; }
    CHECK(ok);
    // 抽查上下半区反转：row31 来自 bottom block0 m=0；row16 来自 bottom block3 m=3
    CHECK_INT(data_pixel[31][5], 100 + 31 * 7 + 5);
    CHECK_INT(data_pixel[16][5], 100 + 16 * 7 + 5);
}

// ============================================================================
// 测试 13..15：温度 LUT / ADC 边界 / VDD 斜率
// ============================================================================
static void test_13_temp_lut_all_nodes(){
    reset_all();
    int col, dt; bool ta_ok;
    // 环境温度列坐标边界
    temp_lut_column(2782, &col, &dt, &ta_ok); CHECK_INT(col, 0); CHECK_INT(dt, 0); CHECK(ta_ok);
    temp_lut_column(2882, &col, &dt, &ta_ok); CHECK_INT(col, 1); CHECK_INT(dt, 0); CHECK(ta_ok);
    temp_lut_column(3381, &col, &dt, &ta_ok); CHECK_INT(col, 5); CHECK_INT(dt, 99); CHECK(ta_ok);
    temp_lut_column(3382, &col, &dt, &ta_ok); CHECK_INT(col, 5); CHECK_INT(dt, 100); CHECK(ta_ok);
    temp_lut_column(3383, &col, &dt, &ta_ok); CHECK_INT(col, 5); CHECK_INT(dt, 100); CHECK(!ta_ok);
    temp_lut_column(2700, &col, &dt, &ta_ok); CHECK_INT(col, 0); CHECK_INT(dt, 0); CHECK(!ta_ok);

    // 全部节点 + 边界：与独立公式逐项比较
    bool ok = true; int checked = 0;
    const int offs[4] = {0, 1, 512, 1023};
    for (int c = 0; c < NROFTAELEMENTS - 1; c++) {
        for (int d : {0, 1, 37, 100}) {
            for (int row = 0; row < NROFADELEMENTS - 1; row += ((row < 8 || row > 1588) ? 1 : 17)) {
                for (int fi = 0; fi < 4; fi++) {
                    int f = offs[fi];
                    int64_t ad16 = (int64_t)row * 1024 + f;
                    bool inv = false;
                    int32_t got = temp_lut_eval(ad16, c, d, &inv);
                    int64_t t00 = TempTable[row][c], t01 = TempTable[row][c+1];
                    int64_t t10 = TempTable[row+1][c], t11 = TempTable[row+1][c+1];
                    bool exp_inv = (t00 == 0 || t01 == 0 || t10 == 0 || t11 == 0);
                    int64_t top = t00 * (100 - d) + t01 * d;
                    int64_t bot = t10 * (100 - d) + t11 * d;
                    int64_t exp = (top * (1024 - f) + bot * f + 200) / 400;
                    if (got != (int32_t)exp || inv != exp_inv) ok = false;
                    checked++;
                }
            }
        }
    }
    CHECK(ok);
    CHECK(checked > 8000);
    // 全覆盖所有行 f=0（验证每个 LUT 节点）
    bool ok2 = true;
    for (int c = 0; c < 6; c++) {
        for (int row = 0; row < 1594; row++) {
            bool inv = false;
            int32_t got = temp_lut_eval((int64_t)row * 1024, c, 0, &inv);
            int64_t exp = ((int64_t)TempTable[row][c] * 100 * 1024 + 200) / 400;
            if (got != (int32_t)exp) ok2 = false;
        }
    }
    CHECK(ok2);
}

static void test_14_adc_negative_and_large(){
    reset_all();
    bool inv = false;
    temp_lut_eval(-5, 2, 0, &inv);
    CHECK(inv);
    temp_lut_eval(-100000, 2, 0, &inv);
    CHECK(inv);
    int64_t adMax = (int64_t)(NROFADELEMENTS - 1) * 64 * 16;
    temp_lut_eval(adMax + 1, 2, 0, &inv);
    CHECK(inv);
    temp_lut_eval(adMax, 2, 0, &inv);
    CHECK(!inv);
    // > 65535 的 ADC 不得被 uint16 回绕：row = ad16>>10 = 97, f = 672
    int64_t ad = 100000;
    int32_t got = temp_lut_eval(ad, 2, 0, &inv);
    CHECK(!inv);
    int row = (int)(ad >> 10);
    int f = (int)(ad - ((int64_t)row << 10));
    int64_t t0 = TempTable[row][2], t1 = TempTable[row+1][2];
    int64_t exp = (t0 * 100 * (1024 - f) + t1 * 100 * f + 200) / 400;
    CHECK_INT(row, 97);
    CHECK_INT(f, 672);
    CHECK_INT(got, (int32_t)exp);
    // 最大行 1593 限制
    int32_t v = temp_lut_eval(adMax, 2, 0, &inv);
    CHECK_INT(v, temp_lut_eval((int64_t)1593 * 1024 + 1024, 2, 0, &inv));
}

static void test_15_vdd_fractional_slope(){
    reset_all();
    // 斜率 127/512 <1：原版整除得 0，新算法先乘后除
    CHECK_INT(vdd_ref_calc(256, 1000, 1127, 0, 512), 63);
    CHECK_INT(vdd_ref_calc(300, 1000, 1127, 0, 512), 74);
    CHECK_INT(vdd_ref_calc(100, 1000, 1127, 0, 512), 24);
    // 负 PTAT 差值也应截断为 0 方向，不崩溃
    (void)vdd_ref_calc(100, 1000, 1127, 0, 0);
}

// ============================================================================
// 测试 16：定点对称舍入
// ============================================================================
static void test_16_signed_fixed_rounding(){
    CHECK_INT(div_round_sym(127, 256), 0);
    CHECK_INT(div_round_sym(128, 256), 1);
    CHECK_INT(div_round_sym(-127, 256), 0);
    CHECK_INT(div_round_sym(-128, 256), -1);
    CHECK_INT(div_round_sym(300, 256), 1);
    CHECK_INT(div_round_sym(-300, 256), -1);
    CHECK_INT(div_round_sym(0, 128), 0);
    CHECK_INT(div_round_sym(64, 128), 1);
    CHECK_INT(div_round_sym(-64, 128), -1);
}

// ============================================================================
// 测试 17：坏点修复早于统计（Q8 域）
// ============================================================================
static void test_17_deadpix_before_stats(){
    reset_all(); build_valid_eeprom();
    g_bus.ee[E_NROFDEFPIX] = 1;
    ee16(E_DEADPIXADR, 10 * 32 + 10); // ROI 内坏点
    g_bus.ee[E_DEADPIXMASK] = 0xFF;
    CHECK(test_boot(30));
    sensor_set_pixel(10, 10, 200); // 坏点原始值异常偏高（会导致高温）
    CHECK(run_until_publish());
    ThermalFrame* f = frame_bus_latest();
    CHECK(f != nullptr);
    if (f) {
        CHECK_INT(deadpixadr[0], 330);
        CHECK(frame_pixel_valid(f, 10, 10));
        CHECK_INT(f->q8[10][10], f->q8[10][11]); // 被 8 邻域均值修复为正常像素值
        CHECK(!(f->peakRow == 10 && f->peakCol == 10));
        CHECK_INT(f->high, f->q8[10][11]);
    }
}

// ============================================================================
// 测试 18..20：标定/有效性规则
// ============================================================================
static void test_18_table_mismatch(){
    reset_all(); build_valid_eeprom();
    ee16(E_TABLENUMBER1, 112);
    CHECK(test_boot());
    CHECK(run_until_publish());
    ThermalFrame* f = frame_bus_latest();
    CHECK(f && f->calibrated == 0);
    CHECK((f->calReason & 1) != 0);
    CHECK(!frame_stats_valid(f));
}

static void test_19_edge_clipped_center_valid(){
    reset_all(); build_valid_eeprom();
    CHECK(test_boot(30));
    sensor_set_pixel(0, 0, 60000);  // 角落像元超出 ADC 有效范围
    CHECK(run_until_publish());
    ThermalFrame* f = frame_bus_latest();
    CHECK(f && f->clipped == 1);
    CHECK_INT(f->roiClipped, 0);
    CHECK(frame_pixel_valid(f, 0, 0) == false);
    CHECK(frame_stats_valid(f) == true);
    CHECK(frame_hta_valid(f) == false);
}

static void test_20_roi_clipped(){
    reset_all(); build_valid_eeprom();
    CHECK(test_boot(30));
    sensor_set_pixel(10, 10, 60000);
    CHECK(run_until_publish());
    ThermalFrame* f = frame_bus_latest();
    CHECK(f && f->clipped >= 1);
    CHECK_INT(f->roiClipped, 1);
    CHECK(!frame_stats_valid(f));
    CHECK(!frame_hta_valid(f));
}

// ============================================================================
// 测试 21..22 / 27 / 39：三缓冲、暂停、恢复、并发
// ============================================================================
static void fill_frame_marker(ThermalFrame* f, uint32_t marker){
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) f->q8[y][x] = (int32_t)marker;
    f->low = f->high = f->mean = (int32_t)marker;
    f->clipped = 0; f->roiClipped = 0; f->calibrated = 1;
    f->peakRow = 3; f->peakCol = 3;
}

static void test_21_22_pause_resume_bus(){
    reset_all();
    uint32_t t = 1000;
    ThermalFrame* w = frame_bus_writing();
    fill_frame_marker(w, 1);
    frame_bus_publish(t, nullptr);
    ThermalFrame* view = nullptr;
    CHECK(frame_bus_take(&view));
    CHECK_INT(view->seq, 1);
    CHECK_INT(view->q8[5][5], 1);
    // 暂停：不取帧，核心0继续发布 100 帧
    for (int i = 2; i <= 101; i++) {
        ThermalFrame* ww = frame_bus_writing();
        fill_frame_marker(ww, (uint32_t)i);
        t += 100;
        frame_bus_publish(t, nullptr);
    }
    // view 仍保持暂停时的帧，未被覆盖
    CHECK_INT(view->seq, 1);
    CHECK_INT(view->q8[0][0], 1);
    CHECK_INT(view->q8[31][31], 1);
    CHECK_INT(g_fb_replaced, 99); // 100 帧中首帧进入空 pending，其余 99 帧覆盖未消费 pending
    // 恢复：一次取帧立刻得到最新帧（不逐帧回放）
    ThermalFrame* v2 = nullptr;
    CHECK(frame_bus_take(&v2));
    CHECK_INT(v2->seq, 101);
    CHECK_INT(v2->q8[7][9], 101);
    // 没有新帧时不再取到新帧
    ThermalFrame* v3 = nullptr;
    CHECK(!frame_bus_take(&v3));
    CHECK_INT(v3->seq, 101);
}

struct ThreadCtx { int iters; volatile LONG writerDone; volatile int torn; volatile int consumed; volatile int errors; };

static DWORD WINAPI writer_thread(LPVOID param){
    ThreadCtx* c = (ThreadCtx*)param;
    for (int i = 1; i <= c->iters; i++) {
        ThermalFrame* w = frame_bus_writing();
        fill_frame_marker(w, (uint32_t)i * 3u + 1u);
        frame_bus_publish((uint32_t)i, nullptr);
        if ((i & 63) == 0) Sleep(0);
    }
    InterlockedExchange(&c->writerDone, 1);
    return 0;
}
static DWORD WINAPI reader_thread(LPVOID param){
    ThreadCtx* c = (ThreadCtx*)param;
    ThermalFrame* view = nullptr;
    for (;;) {
        ThermalFrame* v = nullptr;
        if (frame_bus_take(&v)) {
            // 校验整帧一致（所有 1024 像元与统计值来自同一序号）
            uint32_t m = (uint32_t)v->q8[0][0];
            bool ok = ((m % 3u) == 1u);
            for (int y = 0; y < 32 && ok; y++)
                for (int x = 0; x < 32; x++)
                    if ((uint32_t)v->q8[y][x] != m) { ok = false; break; }
            if (v->high != (int32_t)m || v->low != (int32_t)m || v->mean != (int32_t)m) ok = false;
            if (!ok) InterlockedIncrement((volatile LONG*)&c->torn);
            c->consumed++;
        } else if (c->writerDone) {
            break; // 写线程已结束且没有新的 pending 帧
        } else {
            SwitchToThread();
        }
    }
    (void)view;
    return 0;
}

static void test_39_multithread_bus(){
    reset_all();
    ThreadCtx ctx; ctx.iters = 20000; ctx.writerDone = 0; ctx.torn = 0; ctx.consumed = 0; ctx.errors = 0;
    HANDLE hw = CreateThread(nullptr, 0, writer_thread, &ctx, 0, nullptr);
    HANDLE hr = CreateThread(nullptr, 0, reader_thread, &ctx, 0, nullptr);
    WaitForSingleObject(hw, 30000);
    WaitForSingleObject(hr, 30000);
    CloseHandle(hw); CloseHandle(hr);
    CHECK(ctx.writerDone == 1);
    CHECK(ctx.consumed > 1000);
    CHECK_INT(ctx.torn, 0);
    printf("  info: writer 20000 frames, reader consumed %d frames (rest overwritten by design)\n", (int)ctx.consumed);
}

// ============================================================================
// 测试 23：触摸/屏幕最边缘映射
// ============================================================================
static void test_23_touch_edge_mapping(){
    reset_all();
    int sx, sy;
    algo_screen_to_source(20, 0, 20, 0, &sx, &sy);     CHECK_INT(sx, 0);  CHECK_INT(sy, 31);
    algo_screen_to_source(259, 239, 20, 0, &sx, &sy);   CHECK_INT(sx, 31); CHECK_INT(sy, 0);
    algo_screen_to_source(20 + 120, 0 + 120, 20, 0, &sx, &sy); CHECK_INT(sx, 16); CHECK_INT(sy, 15);
    bool ok = true;
    for (int y = 0; y < 240; y += 3)
        for (int x = 0; x < 240; x += 3) {
            algo_screen_to_source(20 + x, y, 20, 0, &sx, &sy);
            if (sx < 0 || sx > 31 || sy < 0 || sy > 31) ok = false;
        }
    CHECK(ok);
    // 源像素中心 -> 输出坐标（光标追踪位置）范围与单调性
    int prev = -1;
    for (int s = 0; s < 32; s++) {
        int p = algo_src_to_out(s);
        if (p < 0 || p > 239 || p <= prev) ok = false;
        prev = p;
    }
    CHECK(ok);
    CHECK_INT(algo_src_to_out(0), 3);
    CHECK_INT(algo_src_to_out(31), 236);
    CHECK_INT(algo_out_to_src(239), 31);
    CHECK_INT(algo_out_to_src(0), 0);
}

// ============================================================================
// 测试 24：切换图像模式不得改变同一测量帧的测温数据
// ============================================================================
static void test_24_mode_switch_keeps_measurement(){
    reset_all();
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.seq = 1; f.ms = 1000; f.calibrated = 1; f.calReason = 0; f.clipped = 0; f.roiClipped = 0;
    int32_t base = q8_from_celsius(25.0f);
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++) f.q8[y][x] = base + rnd_int(-3000, 3000);
    compute_stats(&f);
    ThermalFrame snap = f;
    for (int mode = 0; mode < 4; mode++) {
        f.ms += 120; f.seq++;
        ThermalFrame before = f;
        algo_process_frame(&f, (uint8_t)mode, true);
        CHECK(memcmp(&f, &before, sizeof(ThermalFrame)) == 0);  // 视觉链只读测量帧
    }
    CHECK(memcmp(&f.q8, &snap.q8, sizeof(f.q8)) == 0);
    CHECK_INT(f.high, snap.high);
    CHECK_INT(f.low, snap.low);
    CHECK_INT(f.mean, snap.mean);
    CHECK_NEAR(celsius_from_q8(f.high), celsius_from_q8(snap.high), 1e-6);
}

// ============================================================================
// 测试 25..26：OSD 截止/过期数据抑制
// ============================================================================
static void test_25_26_osd_stale(){
    reset_all();
    uint32_t now = 1000, until = 2800;
    CHECK(deadline_active(now, until));
    CHECK(deadline_active(until - 1, until));
    CHECK(!deadline_active(until, until));
    CHECK(!deadline_active(until + 1, until));
    // 32 位回绕
    CHECK(deadline_active(0xFFFFFFF0u, 0x00000010u));
    CHECK(!deadline_active(0x00000020u, 0x00000010u));

    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.seq = 5; f.ms = 1000; f.calibrated = 1; f.clipped = 0; f.roiClipped = 0;
    f.low = f.high = f.mean = q8_from_celsius(25.0f);
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) f.q8[y][x] = f.low;
    CHECK(frame_age_valid(1000, 1000));
    CHECK(frame_age_valid(2500, 1000));
    CHECK(!frame_age_valid(2501, 1000));
    CHECK(hta1_send_allowed(&f, 2500));
    CHECK(!hta1_send_allowed(&f, 2600));      // 过期禁止发送
    CHECK(!hta1_send_allowed(nullptr, 1500));
    ThermalFrame fc = f; fc.clipped = 1;       // 含无效温度禁止发送
    CHECK(!hta1_send_allowed(&fc, 1500));
    uint8_t buf[HTA1_PACKET_LEN];
    CHECK_INT(hta1_build_packet(&fc, 4.0f, 0, buf), 0);
    CHECK_INT(hta1_build_packet(&f, 4.0f, 0, buf), HTA1_PACKET_LEN);
    // 回绕时年龄判定
    CHECK(frame_age_valid(0x00000200u, 0xFFFFFF00u));   // 跨回绕 768ms
    CHECK(!frame_age_valid(0x00001000u, 0xFFFFFA00u));  // 跨回绕 5632ms
}

// ============================================================================
// 测试 28..30：HTA1 打包、CRC、Python 兼容、USB 分段发送
// ============================================================================
static void test_28_29_30_hta1(){
    reset_all();
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.seq = 7; f.ms = 5000; f.calibrated = 1; f.clipped = 0; f.roiClipped = 0;
    f.low = q8_from_celsius(21.5f); f.high = q8_from_celsius(30.25f); f.mean = q8_from_celsius(25.0f);
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++) f.q8[y][x] = q8_from_celsius(20.0f + (float)((y * 32 + x) % 100) * 0.1f);
    static uint8_t pkt[HTA1_PACKET_LEN];
    uint16_t n = hta1_build_packet(&f, 4.123f, 0, pkt);
    CHECK_INT(n, 4125);
    CHECK(pkt[0] == 'H' && pkt[1] == 'T' && pkt[2] == 'A' && pkt[3] == '1');
    CHECK_INT(pkt[4] | (pkt[5] << 8), 32);
    CHECK_INT(pkt[6] | (pkt[7] << 8), 32);
    CHECK_INT(pkt[8], 0);
    // 温度数组逐项校验（小端 float）
    bool ok = true;
    for (int i = 0; i < 1024; i++) {
        float got; memcpy(&got, pkt + 9 + i * 4, 4);
        float exp = celsius_from_q8(f.q8[i / 32][i % 32]);
        if (fabsf(got - exp) > 1e-4f) ok = false;
    }
    CHECK(ok);
    float extra[4];
    for (int i = 0; i < 4; i++) memcpy(&extra[i], pkt + 9 + 4096 + i * 4, 4);
    CHECK_NEAR(extra[0], celsius_from_q8(f.high), 1e-4);
    CHECK_NEAR(extra[1], celsius_from_q8(f.low), 1e-4);
    CHECK_NEAR(extra[2], celsius_from_q8(f.mean), 1e-4);
    CHECK_NEAR(extra[3], 4.123f, 1e-5);
    uint32_t crcField; memcpy(&crcField, pkt + 4121, 4);
    uint32_t crcCalc = hta1_crc32_like(pkt + 9, 4112);
    CHECK_INT(crcField, crcCalc);
    // 与 Python 接收脚本同一算法（独立重新实现一次）
    uint32_t crc2 = 0x12345678u;
    for (int i = 9; i < 4121; i++) { crc2 ^= pkt[i]; crc2 = ((crc2 << 1) | (crc2 >> 31)) & 0xFFFFFFFFu; }
    CHECK_INT(crc2, crcField);
    // 写盘供外部 python 脚本校验
    FILE* fp = fopen("last_packet.bin", "wb");
    if (fp) { fwrite(pkt, 1, n, fp); fclose(fp); }

    // 非阻塞发送：avail=0 且超过 500ms 无进展 -> 放弃
    Hta1Tx tx; hta1_tx_init(&tx);
    hta1_tx_begin(&tx, 1000);
    uint8_t* ptr = nullptr;
    CHECK_INT(hta1_tx_next(&tx, 0, 1100, true, &ptr), 0);
    CHECK(tx.active);
    CHECK_INT(hta1_tx_next(&tx, 0, 1200, true, &ptr), 0);
    CHECK(tx.active);
    CHECK_INT(hta1_tx_next(&tx, 0, 1601, true, &ptr), 0);
    CHECK(!tx.active); // 超过 500ms 无进展，放弃当前包
    // USB 断开立即放弃
    hta1_tx_begin(&tx, 2000);
    CHECK_INT(hta1_tx_next(&tx, 100, 2001, false, &ptr), 0);
    CHECK(!tx.active);
    // 正常分片发送（avail 变化）完整收到 4125 字节
    hta1_tx_begin(&tx, 3000);
    uint32_t now = 3000; int total = 0; bool same = true;
    uint8_t recv[HTA1_PACKET_LEN];
    while (tx.active) {
        int avail = (total < 1000) ? 137 : 1000;
        int got = hta1_tx_next(&tx, avail, now, true, &ptr);
        if (got > 0) {
            memcpy(recv + total, ptr, got);
            total += got;
            now += 5;
        } else {
            now += 10;
            if (now - tx.last_progress_ms > 500) break;
        }
    }
    CHECK_INT(total, 4125);
    if (total == 4125) same = (memcmp(recv, tx.buf, 4125) == 0);
    CHECK(same);
}

// ============================================================================
// 测试 31..33：三种插值模式与独立 2D 参考逐像素比对
// ============================================================================
static uint8_t ref_idx[240][4];
static int16_t ref_wt[240][4];
static bool ref_ready = false;

static void build_ref_tables(){
    if (ref_ready) return;
    for (int p = 0; p < 240; p++) {
        double f = ((double)p + 0.5) * 32.0 / 240.0 - 0.5;
        if (f < 0) f = 0;
        if (f > 31) f = 31;
        int base = (int)floor(f);
        double t = f - base, t2 = t * t, t3 = t2 * t;
        double wf[4] = {0.5 * (-t3 + 2 * t2 - t), 0.5 * (3 * t3 - 5 * t2 + 2), 0.5 * (-3 * t3 + 4 * t2 + t), 0.5 * (t3 - t2)};
        int sum = 0;
        for (int k = 0; k < 4; k++) {
            int ii = base - 1 + k;
            if (ii < 0) ii = 0;
            if (ii > 31) ii = 31;
            ref_idx[p][k] = (uint8_t)ii;
            ref_wt[p][k] = (int16_t)lround(wf[k] * 256.0);
            sum += ref_wt[p][k];
        }
        ref_wt[p][1] = (int16_t)(ref_wt[p][1] + (256 - sum));
    }
    ref_ready = true;
}
static int ref_sample_2d(const uint16_t src[32][32], int dy, int dx, int mode){
    int pv = 239 - dy;
    int32_t sum = 0;
    for (int a = 0; a < 4; a++) {
        int r = ref_idx[pv][a];
        int32_t hsum = 0;
        for (int b = 0; b < 4; b++) hsum += (int32_t)src[r][ref_idx[dx][b]] * (int32_t)ref_wt[dx][b];
        sum += hsum * (int32_t)ref_wt[pv][a];
    }
    int32_t v = (sum + 32768) >> 16;
    if (mode == 2) {
        int r0 = ref_idx[pv][1], r1 = ref_idx[pv][2];
        int c0 = ref_idx[dx][1], c1 = ref_idx[dx][2];
        int mn = src[r0][c0], mx = mn;
        int q = src[r0][c1]; if (q < mn) mn = q; if (q > mx) mx = q;
        q = src[r1][c0]; if (q < mn) mn = q; if (q > mx) mx = q;
        q = src[r1][c1]; if (q < mn) mn = q; if (q > mx) mx = q;
        if (v < mn) v = mn;
        if (v > mx) v = mx;
    }
    if (v < 0) v = 0;
    if (v > 4095) v = 4095;
    return v;
}

static uint16_t g_ident_pal[180];
static uint16_t g_out_img[240 * 240];

static void test_31_32_33_interp(){
    reset_all();
    build_ref_tables();
    for (int i = 0; i < 180; i++) g_ident_pal[i] = (uint16_t)i;
    uint16_t src[32][32];
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++) src[y][x] = (uint16_t)rnd_int(0, 4095);
    // 权重表校验：索引合法、权重和严格 256
    bool okw = true;
    for (int p = 0; p < 240; p++) {
        int s = 0;
        for (int k = 0; k < 4; k++) { s += g_tbl_w[p][k]; if (g_tbl_idx[p][k] > 31) okw = false; }
        if (s != 256) okw = false;
        if (ref_wt[p][0] != g_tbl_w[p][0] || ref_wt[p][1] != g_tbl_w[p][1] ||
            ref_wt[p][2] != g_tbl_w[p][2] || ref_wt[p][3] != g_tbl_w[p][3]) okw = false;
    }
    CHECK(okw);

    long compared = 0;
    for (int mode = 0; mode < 3; mode++) {
        algo_resample_into(src, mode, g_ident_pal, g_out_img);
        bool ok = true;
        for (int dy = 0; dy < 240; dy++) {
            for (int dx = 0; dx < 240; dx++) {
                int exp;
                if (mode == 0) {
                    int pv = 239 - dy;
                    int sy = algo_out_to_src(pv);
                    int sx = algo_out_to_src(dx);
                    exp = (src[sy][sx] * 180) >> 12;
                } else {
                    int v = ref_sample_2d(src, dy, dx, mode);
                    exp = (v * 180) >> 12;
                }
                int got = g_out_img[dy * 240 + dx];
                if (got != exp) {
                    if (ok) printf("  [FAIL] mode %d pixel (dy=%d,dx=%d) got=%d exp=%d\n", mode, dy, dx, got, exp);
                    ok = false;
                }
                compared++;
            }
        }
        CHECK(ok);
    }
    CHECK_INT(compared, 172800);

    // 均匀场景不产生人为纹理（三种插值模式）
    uint16_t uni[32][32];
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) uni[y][x] = 1000;
    for (int mode = 0; mode < 3; mode++) {
        algo_resample_into(uni, mode, g_ident_pal, g_out_img);
        uint16_t expv = (uint16_t)((1000 * 180) >> 12);
        bool ok = true;
        for (int i = 0; i < 240 * 240; i++) if (g_out_img[i] != expv) { ok = false; break; }
        CHECK(ok);
    }
    // 整条视觉链在均匀温度场上也不产生纹理（AUTO）
    reset_all();
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.seq = 1; f.ms = 1000; f.calibrated = 1;
    int32_t base = q8_from_celsius(25.0f);
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) f.q8[y][x] = base;
    compute_stats(&f);
    algo_process_frame(&f, ALGO_MODE_AUTO, true);
    f.ms += 120; f.seq++;
    algo_process_frame(&f, ALGO_MODE_AUTO, true);
    bool same = true;
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) if (g_q12[y][x] != g_q12[0][0]) same = false;
    CHECK(same);
    CHECK(g_q12[0][0] > 0 && g_q12[0][0] < 4095);
}

// ============================================================================
// 测试 34：两个不同强度单像元热点不得同时被裁剪到相同最高亮度
// ============================================================================
static void test_34_two_hotspots(){
    reset_all();
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.seq = 1; f.ms = 1000; f.calibrated = 1;
    int32_t base = q8_from_celsius(25.0f);
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) f.q8[y][x] = base;
    f.q8[10][10] = base + 1280; // +0.5°C
    f.q8[20][20] = base + 3840; // +1.5°C
    compute_stats(&f);
    algo_process_frame(&f, ALGO_MODE_AUTO, false);
    int bg = g_q12[5][5];
    int h1 = g_q12[10][10];
    int h2 = g_q12[20][20];
    printf("  info: bg=%d h1=%d h2=%d\n", bg, h1, h2);
    CHECK(h1 > bg);
    CHECK(h2 > h1);
    CHECK(h1 != h2);
    CHECK(!(h1 == 4095 && h2 == 4095));
}

// ============================================================================
// 测试 35：热源突然消失时无明显拖影（运动直达）
// ============================================================================
static void test_35_hotspot_disappear(){
    reset_all();
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.calibrated = 1;
    int32_t base = q8_from_celsius(25.0f);
    for (int i = 0; i < 20; i++) {
        for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) f.q8[y][x] = base;
        f.q8[10][10] = base + 12800; // +5°C
        f.ms += 120; f.seq++;
        compute_stats(&f);
        algo_process_frame(&f, ALGO_MODE_AUTO, true);
    }
    // 热源消失
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) f.q8[y][x] = base;
    f.ms += 120; f.seq++;
    compute_stats(&f);
    algo_process_frame(&f, ALGO_MODE_AUTO, true);
    CHECK_NEAR(celsius_from_q8(g_tflt[10][10]), 25.0, 0.01);
    CHECK_NEAR(celsius_from_q8(g_twork[10][10]), 25.0, 0.05);
}

// ============================================================================
// 测试 36：NUC 不得污染时域历史
// ============================================================================
static void test_36_nuc_not_pollute_history(){
    reset_all();
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.calibrated = 1;
    int32_t base = q8_from_celsius(25.0f);
    static int32_t bias[32][32];
    for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) bias[y][x] = ((x + y) & 1) ? 300 : -300;
    // 选取 40 个分散的"运动"像素（轮流 ±0.9°C），使 motionPixels 落在 32..512
    static int my[40], mx[40];
    int mp = 0;
    for (int y = 3; y < 29 && mp < 40; y += 4)
        for (int x = 3; x < 29 && mp < 40; x += 6) { my[mp] = y; mx[mp] = x; mp++; }
    for (int fr = 0; fr < 90; fr++) {
        for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) f.q8[y][x] = base + bias[y][x];
        for (int k = 0; k < mp; k++) f.q8[my[k]][mx[k]] += (fr & 1) ? 2300 : -2300;
        f.ms += 120; f.seq++;
        compute_stats(&f);
        algo_process_frame(&f, ALGO_MODE_AUTO, true);
    }
    // 选择未受运动像素影响的内部像素 (内部区域避开 my/mx 行列)
    int py = 5, px = 8;
    bool nearMotion = false;
    for (int k = 0; k < mp; k++) if (abs(my[k] - py) <= 1 && abs(mx[k] - px) <= 1) nearMotion = true;
    CHECK(!nearMotion);
    int32_t raw = base + bias[py][px];
    // tflt 必须是纯时域滤波结果（等于静态原始值），不能被 NUC 反复扣减
    CHECK_INT(g_tflt[py][px], raw);
    // NUC 偏置已学习到非零
    CHECK(abs((int)g_nuc[py][px]) > 100);
    // 应用 NUC 后的视觉场应接近真实均匀温度 base
    CHECK_NEAR(celsius_from_q8(g_twork[py][px]), 25.0, 0.35);
    printf("  info: nuc=%d tflt=%.3fC twork=%.3fC\n", (int)g_nuc[py][px],
           celsius_from_q8(g_tflt[py][px]), celsius_from_q8(g_twork[py][px]));
}

// ============================================================================
// 测试 37..38：CLAHE 单调/端点 + 随机帧数值边界
// ============================================================================
static void test_37_clahe_monotonic(){
    reset_all();
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.calibrated = 1;
    for (int fr = 0; fr < 8; fr++) {
        int32_t base = q8_from_celsius(20.0f + fr);
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) f.q8[y][x] = base + rnd_int(0, 6000) - 2000;
        f.ms += 120; f.seq++;
        compute_stats(&f);
        algo_process_frame(&f, (fr % 3 == 0) ? ALGO_MODE_HDR : ((fr % 3 == 1) ? ALGO_MODE_AUTO : ALGO_MODE_SMOOTH), true);
        bool ok = true;
        for (int tr = 0; tr < 4; tr++)
            for (int tc = 0; tc < 4; tc++) {
                if (g_cl_lut[tr][tc][0] != 0) ok = false;
                if (g_cl_lut[tr][tc][32] != 4096) ok = false;
                for (int b = 1; b < 33; b++) if (g_cl_lut[tr][tc][b] < g_cl_lut[tr][tc][b - 1]) ok = false;
            }
        CHECK(ok);
        bool rangeOk = true;
        for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) if (g_q12[y][x] > 4095) rangeOk = false;
        CHECK(rangeOk);
    }
}

static void test_38_random_frames_soak(){
    reset_all();
    static uint16_t out[240 * 240];
    bool ok = true;
    for (int fr = 0; fr < 300; fr++) {
        ThermalFrame f;
        memset(&f, 0, sizeof(f));
        f.calibrated = 1;
        f.seq = (uint32_t)(fr + 1);
        f.ms = (uint32_t)(fr * 120 + 1000);
        int32_t base = q8_from_celsius(15.0f + rnd_f() * 20.0f);
        int amp = 500 + (int)(rnd_f() * 8000);
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++)
                f.q8[y][x] = base + rnd_int(-amp, amp) + ((rnd() % 97 == 0) ? 40000 : 0);
        if ((fr % 7) == 0) {
            f.clippedCols[rnd() % 32] |= (1u << (rnd() % 32));
        }
        f.clipped = 0; bool roiClip = false;
        for (int y = 0; y < 32; y++) {
            f.clipped = (uint16_t)(f.clipped + __builtin_popcount(f.clippedCols[y]));
            if (y >= 3 && y <= 29 && (f.clippedCols[y] & 0x3FFFFFF8u)) roiClip = true;
        }
        f.roiClipped = roiClip ? 1 : 0;
        compute_stats(&f);
        int mode = rnd() % 4;
        algo_process_frame(&f, (uint8_t)mode, (rnd() & 1) != 0);
        if (!(g_floor <= g_low && g_low <= g_high && g_high <= g_ceil)) { ok = false; printf("  [FAIL] range invariant fr=%d\n", fr); break; }
        for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) if (g_q12[y][x] > 4095) { ok = false; break; }
        int rmode = fr % 3;
        algo_resample_into(g_q12, rmode, g_ident_pal, out);
        for (int i = 0; i < 240 * 240; i++) if (out[i] >= 180) { ok = false; break; }
        if (!ok) break;
    }
    CHECK(ok);
}

// ============================================================================
// 测试 40：看门狗判定
// ============================================================================
static void test_40_watchdog(){
    reset_all();
    CHECK(!wdt_should_reboot(1000, 8000, 10, true, 8000));  // 7.0s 正常
    CHECK(!wdt_should_reboot(1000, 9000, 10, true, 8000));  // 恰好 8.0s：不大于阈值
    CHECK(wdt_should_reboot(1000, 9001, 10, true, 8000));   // 8.001s 超时
    CHECK(!wdt_should_reboot(1000, 9001, 0, true, 8000));   // 核心1 尚未完成首轮循环（启动阶段）
    CHECK(!wdt_should_reboot(1000, 9001, 10, false, 8000)); // 传感器未就绪
    CHECK(!wdt_should_reboot(0xFFFFF000u, 0x00000100u, 10, true, 8000)); // 回绕后 4.352s 正常
    CHECK(wdt_should_reboot(0xFFFFF000u, 0x00001100u, 10, true, 8000));  // 回绕后 8.448s 超时
}

// ============================================================================
// 合成噪声测试（文档第二十九节：6 个 [-512,+512] Q8 均匀随机偏差，130 帧，dt=120ms）
// ============================================================================
static float uniform6_sum_q8(){
    int32_t s = 0;
    for (int i = 0; i < 6; i++) s += (int32_t)(rnd() % 1025u) - 512;
    return (float)s;
}

static void run_noise_mode(uint8_t mode, const char* name, double* inRms, double* outRms, int seed){
    reset_all();
    g_rng = (uint32_t)seed;
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.calibrated = 1;
    int32_t base = q8_from_celsius(25.0f);
    double inAcc = 0, outAcc = 0;
    long nSamples = 0;
    for (int fr = 0; fr < 130; fr++) {
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++)
                f.q8[y][x] = base + (int32_t)uniform6_sum_q8();
        f.ms = (uint32_t)(fr * 120);
        f.seq = (uint32_t)(fr + 1);
        compute_stats(&f);
        if (fr >= 30) {
            for (int y = 0; y < 32; y++)
                for (int x = 0; x < 32; x++) {
                    double di = (double)(f.q8[y][x] - base) / 2560.0;
                    inAcc += di * di;
                }
        }
        algo_process_frame(&f, mode, true);
        if (fr >= 30) {
            for (int y = 0; y < 32; y++)
                for (int x = 0; x < 32; x++) {
                    double dout = (double)(g_twork[y][x] - base) / 2560.0;
                    outAcc += dout * dout;
                    nSamples++;
                }
        }
    }
    *inRms = sqrt(inAcc / (double)nSamples);
    *outRms = sqrt(outAcc / (double)nSamples);
    printf("  %-6s  input RMS=%.4f C  output RMS=%.4f C  (noiseQ8=%d)\n", name, *inRms, *outRms, g_noiseQ8);
}

static void test_synthetic_noise(){
    double inA, outA, inS, outS, inH, outH;
    run_noise_mode(ALGO_MODE_AUTO,   "AUTO",   &inA, &outA, 12345);
    run_noise_mode(ALGO_MODE_SMOOTH, "SMOOTH", &inS, &outS, 12345);
    run_noise_mode(ALGO_MODE_HDR,    "HDR",    &inH, &outH, 12345);
    CHECK(inA > 0.27 && inA < 0.30);
    CHECK(inS > 0.27 && inS < 0.30);
    CHECK(inH > 0.27 && inH < 0.30);
    CHECK(outA < 0.20);
    CHECK(outS < 0.13);
    CHECK(outH < 0.22);
    CHECK(outS < outA); // 更强时域积分应更平滑
    CHECK(outH > outA); // HDR 细节增强会放大更多残差

    // 低噪声 -> 高噪声切换恢复测试（防止噪声估计被运动误判锁死）
    reset_all();
    g_rng = 777;
    ThermalFrame f;
    memset(&f, 0, sizeof(f));
    f.calibrated = 1;
    int32_t base = q8_from_celsius(25.0f);
    int fr = 0;
    for (; fr < 50; fr++) {
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) {
                int32_t s = 0;
                for (int i = 0; i < 6; i++) s += (int32_t)(rnd() % 9u) - 4; // 极小噪声
                f.q8[y][x] = base + s;
            }
        f.ms = (uint32_t)(fr * 120); f.seq = (uint32_t)(fr + 1);
        compute_stats(&f);
        algo_process_frame(&f, ALGO_MODE_AUTO, true);
    }
    int32_t lowNoise = g_noiseQ8;
    double outAcc = 0; long cnt = 0;
    for (; fr < 50 + 60; fr++) {
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++)
                f.q8[y][x] = base + (int32_t)uniform6_sum_q8();
        f.ms = (uint32_t)(fr * 120); f.seq = (uint32_t)(fr + 1);
        compute_stats(&f);
        algo_process_frame(&f, ALGO_MODE_AUTO, true);
        if (fr >= 50 + 30) {
            for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x++) {
                double d = (double)(g_twork[y][x] - base) / 2560.0;
                outAcc += d * d; cnt++;
            }
        }
    }
    double outAfter = sqrt(outAcc / (double)cnt);
    printf("  low->high noise: lowNoiseQ8=%d finalNoiseQ8=%d finalOutRMS=%.4f C\n", (int)lowNoise, g_noiseQ8, outAfter);
    CHECK(lowNoise < 300);
    CHECK(g_noiseQ8 > 450);       // 噪声估计成功跟随上升，未锁死
    CHECK(outAfter < 0.22);       // 恢复后滤波仍然有效
}

// ============================================================================
// main
// ============================================================================
#define RUN_TEST(name, fn) do { g_cur = name; int f0 = g_fail; printf("== %s\n", name); fn(); printf("   -> %s\n", (g_fail == f0) ? "PASS" : "FAIL"); } while(0)

int main(){
    RUN_TEST("01 EEPROM valid/invalid params", test_01_eeprom_valid_invalid);
    RUN_TEST("02 EEPROM short read", test_02_eeprom_short_read);
    RUN_TEST("04 deadpix addr 512/1023 mapping", test_04_deadpix_addr);
    RUN_TEST("05 EEPROM row arrangement", test_05_eeprom_row_arrangement);
    RUN_TEST("06 BLIND/PTAT/VDD boot order", test_06_boot_sequence);
    RUN_TEST("07 BLIND every 10 images", test_07_blind_every_10_images);
    RUN_TEST("08 sensor half read short", test_08_sensor_short_read);
    RUN_TEST("09 wrong block status", test_09_wrong_block_status);
    RUN_TEST("10 EOC timeout & recovery", test_10_eoc_timeout_recovery);
    RUN_TEST("11 micros wrap", test_11_micros_wrap);
    RUN_TEST("12 raw row/col mapping", test_12_raw_row_col_mapping);
    RUN_TEST("13 temp LUT nodes & boundaries", test_13_temp_lut_all_nodes);
    RUN_TEST("14 ADC negative/large values", test_14_adc_negative_and_large);
    RUN_TEST("15 VDD fractional slope", test_15_vdd_fractional_slope);
    RUN_TEST("16 signed fixed-point rounding", test_16_signed_fixed_rounding);
    RUN_TEST("17 deadpix repair before stats", test_17_deadpix_before_stats);
    RUN_TEST("18 table mismatch", test_18_table_mismatch);
    RUN_TEST("19 edge clipped center valid", test_19_edge_clipped_center_valid);
    RUN_TEST("20 ROI clipped suppress", test_20_roi_clipped);
    RUN_TEST("21/22/27 pause/resume/no-new-frame bus", test_21_22_pause_resume_bus);
    RUN_TEST("23 touch edge mapping", test_23_touch_edge_mapping);
    RUN_TEST("24 mode switch keeps measurement", test_24_mode_switch_keeps_measurement);
    RUN_TEST("25/26 OSD expiry & stale suppression", test_25_26_osd_stale);
    RUN_TEST("28/29/30 HTA1 packet & nonblocking tx", test_28_29_30_hta1);
    RUN_TEST("31/32/33 interpolation vs 2D reference", test_31_32_33_interp);
    RUN_TEST("34 two hotspots dynamic range", test_34_two_hotspots);
    RUN_TEST("35 hotspot disappear no ghost", test_35_hotspot_disappear);
    RUN_TEST("36 NUC does not pollute history", test_36_nuc_not_pollute_history);
    RUN_TEST("37 CLAHE monotonic & endpoints", test_37_clahe_monotonic);
    RUN_TEST("38 300 random frame soak", test_38_random_frames_soak);
    RUN_TEST("39 multithread 20000 frames", test_39_multithread_bus);
    RUN_TEST("40 watchdog decision", test_40_watchdog);
    printf("== synthetic noise (6x uniform [-512,512] Q8, 130 frames, dt=120ms)\n");
    test_synthetic_noise();

    printf("\n==== RESULT: PASS=%d FAIL=%d ====\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
