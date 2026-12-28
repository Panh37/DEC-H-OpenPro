// 主机模拟：自研 Wire 的行为模型（EEPROM 0x50 + HTPA 传感器 0x1A）
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "Arduino.h"

struct MockBus {
    // ---- EEPROM ----
    uint8_t ee[8192];
    uint16_t ee_ptr = 0;
    int ee_short_once = 0;        // >0: 下一次 EEPROM 读少返回 1 字节并清零

    // ---- 事务状态 ----
    uint8_t tx_addr = 0;
    uint8_t tx_buf[8];
    int tx_len = 0;
    uint8_t rx[320];
    int rx_len = 0;
    int rx_pos = 0;
    bool timeout_flag = false;

    // ---- 传感器模型 ----
    bool conv_active = false;
    bool conv_done = false;
    uint64_t conv_end_us = 0;
    uint64_t mock_conv_us = 2000;
    uint8_t last_cfg = 0;
    uint8_t last_reg = 0;
    bool never_eoc = false;
    bool override_status = false;
    uint8_t status_override_val = 0;
    int status_read_count = 0;

    // 传感器半区数据：normal block 0..3 -> [0..3]；blind -> [4](top) [5](bottom)
    uint8_t sensor_top[6][258];
    uint8_t sensor_bot[6][258];
    // 短读注入
    bool inject_short = false;
    uint8_t inject_short_reg = 0;
    int inject_short_len = 0;

    // 历史记录
    uint8_t cfg_history[256];
    int cfg_hist_len = 0;
    int trim_writes = 0;
    int write_fail_once = 0;      // >0: 下一次传感器写返回 NAK

    uint8_t status_now() const {
        if (never_eoc) return 0;
        if (!conv_active) return 0;
        if (g_mock_time_us < conv_end_us) return 0;
        if (override_status) return status_override_val;
        return (uint8_t)(0x01 | (last_cfg & 0x36));
    }
};

inline MockBus g_bus;

class TwoWire {
public:
    void setSDA(int){}
    void setSCL(int){}
    void setClock(uint32_t){}
    void begin(){}
    void end(){}
    void setTimeout(uint32_t, bool = false){}
    bool getTimeoutFlag(){ return g_bus.timeout_flag; }
    void clearTimeoutFlag(){ g_bus.timeout_flag = false; }

    void beginTransmission(uint8_t addr){ g_bus.tx_addr = addr; g_bus.tx_len = 0; }
    size_t write(uint8_t b){
        if (g_bus.tx_len < (int)sizeof(g_bus.tx_buf)) g_bus.tx_buf[g_bus.tx_len++] = b;
        return 1;
    }
    uint8_t endTransmission(bool stopBit = true){
        (void)stopBit;
        if (g_bus.tx_addr == 0x50) {
            if (g_bus.tx_len >= 2) g_bus.ee_ptr = (uint16_t)((g_bus.tx_buf[0] << 8) | g_bus.tx_buf[1]);
            return 0;
        }
        if (g_bus.tx_addr == 0x1A) {
            if (g_bus.tx_len == 0) return 0; // 0 长度探测
            uint8_t reg = g_bus.tx_buf[0];
            if (g_bus.write_fail_once > 0) { g_bus.write_fail_once--; return 4; }
            if (reg == 0x01 && g_bus.tx_len >= 2) {
                uint8_t v = g_bus.tx_buf[1];
                if (v & 0x08) { // START：开始一次真实转换
                    if (g_bus.cfg_hist_len < (int)sizeof(g_bus.cfg_history))
                        g_bus.cfg_history[g_bus.cfg_hist_len++] = v;
                    g_bus.last_cfg = v;
                    g_bus.conv_active = true;
                    g_bus.conv_done = false;
                    g_bus.conv_end_us = g_mock_time_us + g_bus.mock_conv_us;
                } else if (v == 0x01) {
                    g_bus.conv_active = false; // 仅唤醒
                }
                return 0;
            }
            if (reg >= 0x03 && reg <= 0x09) { g_bus.trim_writes++; return 0; }
            g_bus.last_reg = reg;
            return 0;
        }
        return 0;
    }
    size_t requestFrom(uint8_t addr, size_t qty){
        g_bus.rx_len = 0; g_bus.rx_pos = 0;
        if (addr == 0x50) {
            size_t got = qty;
            if (g_bus.ee_short_once > 0) { got = qty - 1; g_bus.ee_short_once--; }
            for (size_t i = 0; i < got; i++) g_bus.rx[i] = g_bus.ee[(uint16_t)(g_bus.ee_ptr + i) & 0x1FFF];
            g_bus.rx_len = (int)got;
            return got;
        }
        if (addr == 0x1A) {
            uint8_t reg = g_bus.last_reg;
            if (g_bus.inject_short && reg == g_bus.inject_short_reg) {
                g_bus.inject_short = false;
                g_bus.rx_len = g_bus.inject_short_len;
                for (int i = 0; i < g_bus.rx_len; i++) g_bus.rx[i] = 0xAA;
                return (size_t)g_bus.rx_len;
            }
            if (reg == 0x02) { // STATUS
                g_bus.status_read_count++;
                g_bus.rx[0] = g_bus.status_now();
                g_bus.rx_len = 1;
                return qty >= 1 ? 1 : 0;
            }
            if (reg == 0x0A || reg == 0x0B) { // TOP_HALF / BOTTOM_HALF
                int block = (g_bus.last_cfg >> 4) & 3;
                bool blind = (g_bus.last_cfg & 0x02) != 0;
                int slot;
                const uint8_t* src;
                if (blind) {
                    slot = (reg == 0x0A) ? 4 : 5;
                    src = (reg == 0x0A) ? g_bus.sensor_top[4] : g_bus.sensor_bot[5];
                } else {
                    slot = block;
                    src = (reg == 0x0A) ? g_bus.sensor_top[block] : g_bus.sensor_bot[block];
                }
                (void)slot;
                size_t got = qty;
                for (size_t i = 0; i < got; i++) g_bus.rx[i] = src[i];
                g_bus.rx_len = (int)got;
                return got;
            }
            return 0;
        }
        return 0;
    }
    int available(){ return g_bus.rx_len - g_bus.rx_pos; }
    int read(){ if (g_bus.rx_pos < g_bus.rx_len) return g_bus.rx[g_bus.rx_pos++]; return -1; }
};

inline TwoWire Wire;
inline TwoWire Wire1;
