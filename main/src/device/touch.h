#ifndef _CST816T_H
#define _CST816T_H

// ============================================================================
// touch.h — CST816T 驱动与交互（v6.3 修复版）
//   * 未使用引脚统一 PinNotUsed=254，不初始化不存在的 GPIO
//   * 每次完整读取 7 字节并校验 I2C 实际返回长度，失败不产生触摸事件
//   * 坐标映射：screenX = touchY, screenY = 239 - touchX
//   * 长按亮度从按下时的真实 brightness 开始；松手重置长按与手势去重
//   * 触摸循环不再有固定 5ms 延迟
// ============================================================================
#include <stdint.h>
#include <stdbool.h>
#include <FreeRTOS.h>
#include <task.h>
#include <Arduino.h>
#include "../shared_val.h"
#include "../colormap.h"
#include "screen.h"

#define TOUCH_SDA 2
#define TOUCH_SCL 3

#define PinNotUsed 254
#define TOUCH_RST PinNotUsed
#define TOUCH_INT PinNotUsed
#define TOUCH_LONG_PUSH_T 200

#define I2C_ADDR_CST816T 0x15
#define TOUCH_RAW_W 240
#define TOUCH_RAW_H 280
#define TOUCH_BUF_LEN 7

typedef enum {
    Rotation_0 = 0,
    Rotation_1,
    Rotation_2,
    Rotation_3,
} TouchRotation;

typedef enum :uint8_t {
    None = 0x00,
    SlideDown = 0x01,
    SlideUp = 0x02,
    SlideLeft = 0x03,
    SlideRight = 0x04,
    SingleTap = 0x05,
    DoubleTap = 0x0B,
    LongPress = 0x0C
}Gestures;

typedef struct{
    uint16_t x = 0;
    uint16_t y = 0;
    Gestures gesture = Gestures::None;
    bool touching = false;
    bool isValid = false;
}TouchInfos;

struct data_struct {
    uint16_t x = 0;
    uint16_t y = 0;
    Gestures gesture = Gestures::None;
    bool touching = false;
    bool isValid = false;
};

class CST816T
{
public:
    CST816T();
    CST816T(uint8_t rst_n, uint8_t int_n);
    CST816T(uint8_t sda, uint8_t scl, uint8_t rst_n, uint8_t int_n);
    data_struct tp;
    virtual ~CST816T();

    void begin(void);
    void setRotation(TouchRotation Rotation);
    int update();
    TouchInfos GetTouchInfo(void);

private:
    int sda = PinNotUsed;
    int scl = PinNotUsed;
    uint8_t int_n = PinNotUsed;
    uint8_t rst_n = PinNotUsed;
    uint8_t touch_rotation = Rotation_0;

    static constexpr uint8_t gestureIndex = 1;
    static constexpr uint8_t touchPointNumIndex = 2;
    static constexpr uint8_t touchXHighIndex = 3;
    static constexpr uint8_t touchXLowIndex = 4;
    static constexpr uint8_t touchYHighIndex = 5;
    static constexpr uint8_t touchYLowIndex = 6;

    uint8_t readByte(uint8_t addr);
    void writeByte(uint8_t addr, uint8_t data);
    void busRecover();
};

CST816T::CST816T() {}

CST816T::CST816T(uint8_t rst_n_pin, uint8_t int_n_pin)
{
    rst_n = rst_n_pin;
    int_n = int_n_pin;
}

CST816T::CST816T(uint8_t sda_pin, uint8_t scl_pin, uint8_t rst_n_pin, uint8_t int_n_pin)
{
    sda = sda_pin;
    scl = scl_pin;
    rst_n = rst_n_pin;
    int_n = int_n_pin;
}

CST816T::~CST816T() {}

void CST816T::busRecover(){
    Wire1.end();
    Wire1.setSDA(TOUCH_SDA);
    Wire1.setSCL(TOUCH_SCL);
    Wire1.setClock(400000);
    Wire1.begin();
    Wire1.setTimeout(8, true);   // 触摸 Wire1 超时 8ms，超时后自动重新初始化
}

void CST816T::begin(void) {
    if (sda != PinNotUsed && scl != PinNotUsed) {
        Wire1.setSDA((uint8_t)sda);
        Wire1.setSCL((uint8_t)scl);
    } else {
        Wire1.setSDA(TOUCH_SDA);
        Wire1.setSCL(TOUCH_SCL);
    }
    Wire1.setClock(400000);
    Wire1.begin();
    Wire1.setTimeout(8, true);

    // 仅当引脚有效（!= PinNotUsed=254）时才操作 GPIO
    if (int_n != PinNotUsed) {
        pinMode(int_n, INPUT);
    }
    if (rst_n != PinNotUsed) {
        pinMode(rst_n, OUTPUT);
        digitalWrite(rst_n, LOW);
        delay(10);
        digitalWrite(rst_n, HIGH);
        delay(50);
    }
    (void)readByte(0x15);
    delay(1);
    (void)readByte(0xa7);
    delay(1);
    writeByte(0xEC, 0b00000101);
    delay(1);
    writeByte(0xFA, 0b01110000);
    delay(1);
}

void CST816T::setRotation(TouchRotation Rotation)
{
    touch_rotation = (uint8_t)Rotation;
}

// 完整读取 7 字节，校验实际返回长度；失败返回 isValid=false（不产生错误事件）
TouchInfos CST816T::GetTouchInfo(void){
    TouchInfos info;
    info.isValid = false;
    uint8_t touchData[TOUCH_BUF_LEN];

    Wire1.beginTransmission(I2C_ADDR_CST816T);
    Wire1.write((uint8_t)0);
    if (Wire1.endTransmission(false) != 0) return info;

    uint8_t got = (uint8_t)Wire1.requestFrom((uint8_t)I2C_ADDR_CST816T, (size_t)TOUCH_BUF_LEN);
    if (got != TOUCH_BUF_LEN) {
        while (Wire1.available()) (void)Wire1.read();
        return info;
    }
    for (uint8_t i = 0; i < TOUCH_BUF_LEN; i++) {
        if (!Wire1.available()) return info;
        touchData[i] = (uint8_t)Wire1.read();
    }

    uint8_t nbTouchPoints = touchData[touchPointNumIndex] & 0x0f;
    uint8_t xHigh = touchData[touchXHighIndex] & 0x0f;
    uint8_t xLow  = touchData[touchXLowIndex];
    uint16_t x = (uint16_t)((xHigh << 8) | xLow);
    uint8_t yHigh = touchData[touchYHighIndex] & 0x0f;
    uint8_t yLow  = touchData[touchYLowIndex];
    uint16_t y = (uint16_t)((yHigh << 8) | yLow);
    Gestures gesture = static_cast<Gestures>(touchData[gestureIndex]);

    // 原始坐标合法范围：x 0..239, y 0..279
    if (x >= TOUCH_RAW_W || y >= TOUCH_RAW_H) return info;
    if (gesture != Gestures::None && gesture != Gestures::SlideDown && gesture != Gestures::SlideUp &&
        gesture != Gestures::SlideLeft && gesture != Gestures::SlideRight &&
        gesture != Gestures::SingleTap && gesture != Gestures::DoubleTap &&
        gesture != Gestures::LongPress) return info;

    info.x = x;
    info.y = y;
    info.touching = (nbTouchPoints > 0);
    info.gesture = gesture;
    info.isValid = true;
    return info;
}

int CST816T::update(void){
    TouchInfos data = GetTouchInfo();
    if (data.isValid) {
        tp.x = data.x;
        tp.y = data.y;
        tp.touching = data.touching;
        tp.gesture = data.gesture;
        tp.isValid = true;
    } else {
        tp.isValid = false;   // 读取失败：保留旧状态，不产生错误释放/选点事件
    }
    return 0;
}

uint8_t CST816T::readByte(uint8_t addr) {
    uint8_t rdData = 0xFF;
    uint8_t rdDataCount = 0;
    int tries = 0;
    do {
        Wire1.beginTransmission(I2C_ADDR_CST816T);
        Wire1.write(addr);
        if (Wire1.endTransmission(false) != 0) return 0xFF;
        rdDataCount = (uint8_t)Wire1.requestFrom((uint8_t)I2C_ADDR_CST816T, (size_t)1);
        tries++;
    } while (rdDataCount == 0 && tries < 50);
    if (rdDataCount == 1 && Wire1.available()) rdData = (uint8_t)Wire1.read();
    while (Wire1.available()) (void)Wire1.read();
    return rdData;
}

void CST816T::writeByte(uint8_t addr, uint8_t data) {
    Wire1.beginTransmission(I2C_ADDR_CST816T);
    Wire1.write(addr);
    Wire1.write(data);
    (void)Wire1.endTransmission();
}

CST816T touch(TOUCH_SDA, TOUCH_SCL, TOUCH_RST, TOUCH_INT);

// ---------------------------------------------------------------------------
// 手势：上下滑动切换伪彩（松手后去重状态重置，同一方向可连续触发）
// ---------------------------------------------------------------------------
static uint8_t touch_last_gesture = Gestures::None;

void touch_reset_gesture(){
    touch_last_gesture = Gestures::None;
}

void gesture_handler(uint8_t gesture){
    if (gesture == Gestures::None) return;
    if (touch_last_gesture == gesture) return;
    touch_last_gesture = gesture;
    if (gesture == Gestures::SlideUp){
        priv_cmap();
        ui_request_redraw(UI_REDRAW_RENDER);
        char b[24]; snprintf(b, sizeof(b), "CMAP: %s", colormap_name(cmap_now_choose)); osd_show(b, 0xFFFF);
    } else if (gesture == Gestures::SlideDown){
        next_cmap();
        ui_request_redraw(UI_REDRAW_RENDER);
        char b[24]; snprintf(b, sizeof(b), "CMAP: %s", colormap_name(cmap_now_choose)); osd_show(b, 0xFFFF);
    }
}

void touch_setup(void){
    touch.begin();
}

void touch_loop(void){
    static uint16_t last_x = 0, last_y = 0;
    static uint16_t start_x = 0, start_y = 0;
    static bool long_pushed = false;
    static unsigned long touch_pushed_start_time = 0;
    static bool touched = false;
    static int start_br = 255;

    diag_stage = 51;
    touch.update();
    diag_stage = 52;

    // 读取失败：不改变任何触摸状态（不产生错误事件）
    if (!touch.tp.isValid) return;

    if (touch.tp.touching) {
        // 横屏坐标：screenX = touchY, screenY = 239 - touchX
        uint16_t x = touch.tp.y;
        int sy = 239 - (int)touch.tp.x;
        uint16_t y = (sy < 0) ? 0 : (uint16_t)sy;
        last_x = x; last_y = y;
        gesture_handler(touch.tp.gesture);

        if (!touched) { // 按下沿
            touch_pushed_start_time = millis();
            start_x = x; start_y = y;
            start_br = brightness;   // 从当前真实亮度开始，而不是固定 100
            long_pushed = false;
        }
        if (millis() - touch_pushed_start_time >= TOUCH_LONG_PUSH_T) {
            long_pushed = true;
            int diffy = (int)start_y - (int)y;
            set_brightness(start_br + diffy * 5);
        }
        touched = true;
    } else {
        if (touched) { // 松手沿
            bool in_image = (last_x >= UI_IMG_X && last_x < UI_IMG_X + UI_IMG_W &&
                             last_y >= UI_IMG_Y && last_y < UI_IMG_Y + UI_IMG_H);
            if (!long_pushed && in_image) {
                test_point[0] = last_x;
                test_point[1] = last_y;
                flag_show_cursor = true;
                cursor_mode = 0;               // 选点即进入固定光标模式
                ui_request_redraw(UI_REDRAW_FULL); // 立即触发重绘
            }
            long_pushed = false;
            start_br = brightness;
            touch_reset_gesture();             // 松手重置手势去重状态
        }
        touched = false;
        touch_pushed_start_time = millis();
    }
}

void touch_task(void *ptr){
    for(;;){
        touch_loop();
    }
}

void touch_task_startup(){
  xTaskCreate(touch_task, "touch_task", 2048, NULL, 1, NULL);
}

#endif
