// ============================================================================
// hta1.h — HTA1 二进制测温图传协议（纯 C++17，不依赖 Arduino）
//   'H''T''A''1' + uint16 w(=32) + uint16 h(=32) + uint8 flags
//   + float[1024] 摄氏温度 + float[4] MAX/MIN/AVG/电压 + uint32 自定义 CRC
//   总长度严格 4125 字节；CRC 初值 0x12345678，对温度与附加值每个字节：
//   crc ^= byte; crc = rol32(crc, 1)
// ============================================================================
#ifndef HTA1_H
#define HTA1_H

#include <stdint.h>
#include <string.h>
#include "comm_bus.h"

#define HTA1_PACKET_LEN 4125
#define HTA1_HEADER_LEN 9
#define HTA1_CRC_LEN    4112   // 1024*4 + 4*4

// 测量帧是否可用于 HTA1 发送：存在、未过期、完整可信（无 clipped 像元且已标定）
inline bool hta1_send_allowed(const ThermalFrame* f, uint32_t now_ms, uint32_t max_age_ms = 1500){
    return f && f->seq != 0 && frame_age_valid(now_ms, f->ms, max_age_ms) && frame_hta_valid(f);
}

inline uint32_t hta1_crc32_like(const uint8_t* data, size_t len){
    uint32_t crc = 0x12345678u;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        crc = (crc << 1) | (crc >> 31);
    }
    return crc;
}

inline void hta1_put16(uint8_t* p, uint16_t v){ p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }
inline void hta1_put32(uint8_t* p, uint32_t v){
    p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF); p[3] = (uint8_t)((v >> 24) & 0xFF);
}
inline void hta1_putf(uint8_t* p, float f){ memcpy(p, &f, 4); }

// 从同一份完整测量帧打包；帧含不可信温度或未标定时返回 0（禁止作为正常 HTA1 测温帧发送）
inline uint16_t hta1_build_packet(const ThermalFrame* f, float bat_v, uint8_t flags, uint8_t* out){
    if (!f) return 0;
    if (!frame_hta_valid(f)) return 0; // calibrated && clipped==0
    if (f->roiClipped) return 0;
    out[0] = 'H'; out[1] = 'T'; out[2] = 'A'; out[3] = '1';
    hta1_put16(out + 4, 32);
    hta1_put16(out + 6, 32);
    out[8] = flags;
    uint8_t* tp = out + HTA1_HEADER_LEN;
    for (int y = 0; y < 32; y++) {
        for (int x = 0; x < 32; x++) {
            float c = (float)f->q8[y][x] / 2560.0f - 273.15f;
            hta1_putf(tp, c);
            tp += 4;
        }
    }
    float extra[4] = {
        (float)f->high / 2560.0f - 273.15f,
        (float)f->low  / 2560.0f - 273.15f,
        (float)f->mean / 2560.0f - 273.15f,
        bat_v
    };
    for (int i = 0; i < 4; i++) { hta1_putf(tp, extra[i]); tp += 4; }
    uint32_t crc = hta1_crc32_like(out + HTA1_HEADER_LEN, HTA1_CRC_LEN);
    hta1_put32(out + HTA1_HEADER_LEN + HTA1_CRC_LEN, crc);
    return HTA1_PACKET_LEN;
}

// 非阻塞分段发送状态机（4165 字节数据用静态缓存，按 Serial.availableForWrite 分片推）
struct Hta1Tx {
    uint8_t  buf[HTA1_PACKET_LEN];
    uint16_t len;
    uint16_t pos;
    uint32_t last_progress_ms;
    bool     active;
};

inline void hta1_tx_init(Hta1Tx* t){
    t->len = 0; t->pos = 0; t->last_progress_ms = 0; t->active = false;
}
inline void hta1_tx_begin(Hta1Tx* t, uint32_t now_ms){
    t->len = HTA1_PACKET_LEN; t->pos = 0; t->last_progress_ms = now_ms; t->active = true;
}
// 取下一段可发送数据：返回字节数（0=暂无/已断/超时放弃），*ptr 指向缓冲内起点
inline int hta1_tx_next(Hta1Tx* t, int avail, uint32_t now_ms, bool usb_connected, uint8_t** ptr){
    *ptr = nullptr;
    if (!t->active) return 0;
    if (!usb_connected || (uint32_t)(now_ms - t->last_progress_ms) > 500) {
        t->active = false; // USB 断开或 500ms 无进展：放弃未完成数据包
        return 0;
    }
    if (t->pos >= t->len) { t->active = false; return 0; }
    if (avail <= 0) return 0;
    int rem = (int)t->len - (int)t->pos;
    int n = (rem < avail) ? rem : avail;
    *ptr = t->buf + t->pos;
    t->pos = (uint16_t)(t->pos + n);
    t->last_progress_ms = now_ms;
    if (t->pos >= t->len) t->active = false;
    return n;
}

#endif // HTA1_H
