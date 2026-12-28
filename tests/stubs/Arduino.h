// 主机模拟：最小 Arduino 环境（仅用于离线回归测试）
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

typedef uint8_t byte;

#ifndef PROGMEM
#define PROGMEM
#endif

extern uint64_t g_mock_time_us;

inline unsigned long millis(){ return (unsigned long)(g_mock_time_us / 1000ULL); }
inline unsigned long micros(){ return (unsigned long)((uint32_t)g_mock_time_us); }
inline void delay(unsigned long ms){ g_mock_time_us += (uint64_t)ms * 1000ULL; }
inline void delayMicroseconds(unsigned int us){ g_mock_time_us += us; }

#define OUTPUT 1
#define INPUT 0
#define INPUT_PULLUP 2
#define LOW 0
#define HIGH 1
inline void pinMode(int, int){}
inline void digitalWrite(int, int){}
inline int  digitalRead(int){ return HIGH; }
