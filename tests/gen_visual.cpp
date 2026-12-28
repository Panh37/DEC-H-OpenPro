// 用 v6.5 实际视觉算法生成合成温度场对比图（输出 24bit BMP）
#define HOST_SIM
#include "comm_bus.h"
#include "thermal_algo.h"
#include <stdio.h>
#include <stdlib.h>
#include "gen_pal.h"

static uint32_t rng = 20261228u;
static uint32_t rnd(){ rng = rng * 1664525u + 1013904223u; return rng; }
static int rnd_q8(int amp){ return (int)(rnd() % (uint32_t)(2 * amp + 1)) - amp; }

static void bmp_write(const char* path, int W, int H, const uint8_t* rgb){
    FILE* f = fopen(path, "wb");
    int rowPad = (4 - (W * 3) % 4) % 4;
    int dataSize = (W * 3 + rowPad) * H;
    uint8_t hdr[54] = {0};
    hdr[0]='B'; hdr[1]='M';
    uint32_t fileSize = 54 + dataSize;
    memcpy(hdr + 2, &fileSize, 4);
    uint32_t off = 54; memcpy(hdr + 10, &off, 4);
    uint32_t bisize = 40; memcpy(hdr + 14, &bisize, 4);
    memcpy(hdr + 18, &W, 4); memcpy(hdr + 22, &H, 4);
    uint16_t planes = 1, bpp = 24;
    memcpy(hdr + 26, &planes, 2); memcpy(hdr + 28, &bpp, 2);
    memcpy(hdr + 34, &dataSize, 4);
    fwrite(hdr, 1, 54, f);
    uint8_t pad[3] = {0,0,0};
    for (int y = H - 1; y >= 0; y--) {
        for (int x = 0; x < W; x++) {
            const uint8_t* p = rgb + (y * W + x) * 3;
            uint8_t bgr[3] = {p[2], p[1], p[0]};
            fwrite(bgr, 1, 3, f);
        }
        if (rowPad) fwrite(pad, 1, rowPad, f);
    }
    fclose(f);
}

static void rgb565_to_rgb(uint16_t c, uint8_t* out){
    int r = (c >> 11) & 31, g = (c >> 5) & 63, b = c & 31;
    out[0] = (uint8_t)((r * 255 + 15) / 31);
    out[1] = (uint8_t)((g * 255 + 31) / 63);
    out[2] = (uint8_t)((b * 255 + 15) / 31);
}

int main(){
    static uint16_t img[240 * 240];
    uint8_t* grid = (uint8_t*)calloc(480 * 480 * 3, 1);
    const uint8_t* panels[4];
    static uint8_t pbuf[4][240 * 240 * 3];
    for (int mode = 0; mode < 4; mode++) {
        algo_reset();
        ThermalFrame f; memset(&f, 0, sizeof(f));
        f.calibrated = 1;
        for (int fr = 0; fr < 60; fr++) {
            for (int y = 0; y < 32; y++) {
                for (int x = 0; x < 32; x++) {
                    // 平滑背景梯度 (22..28°C) + 轻微纹理 + 每帧随机噪声 ±0.1°C
                    float c = 22.0f + 6.0f * (float)x / 31.0f + 0.6f * sinf(y * 0.35f) + 0.4f * cosf(x * 0.5f);
                    int32_t q = q8_from_celsius(c) + rnd_q8(256);
                    f.q8[y][x] = q;
                }
            }
            // 两个单像元小热点 (35°C / 33°C) 与一个 2x2 暖块 (31°C)
            f.q8[10][10] = q8_from_celsius(35.0f) + rnd_q8(128);
            f.q8[20][20] = q8_from_celsius(33.0f) + rnd_q8(128);
            f.q8[6][24] = f.q8[6][25] = f.q8[7][24] = f.q8[7][25] = q8_from_celsius(31.0f) + rnd_q8(128);
            f.ms = (uint32_t)(fr * 120); f.seq = (uint32_t)(fr + 1);

            algo_process_frame(&f, (uint8_t)mode, true);
        }
        algo_resample_into(g_q12, 2, kTurbo, img);
        for (int i = 0; i < 240 * 240; i++) rgb565_to_rgb(img[i], pbuf[mode] + i * 3);
        int ox = (mode % 2) * 240, oy = (mode / 2) * 240;
        for (int y = 0; y < 240; y++)
            memcpy(grid + ((oy + y) * 480 + ox) * 3, pbuf[mode] + y * 240 * 3, 240 * 3);
        panels[mode] = pbuf[mode];
    }
    bmp_write("compare_modes.bmp", 480, 480, grid);

    // 插值对比：基于 AUTO 模式的 Q12 场，输出 NEAREST / BICUBIC / EDGE+ / EDGE PRO
    algo_reset();
    ThermalFrame f; memset(&f, 0, sizeof(f)); f.calibrated = 1;
    for (int fr = 0; fr < 60; fr++) {
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++) {
                float c = 22.0f + 6.0f * (float)x / 31.0f + 0.6f * sinf(y * 0.35f) + 0.4f * cosf(x * 0.5f);
                f.q8[y][x] = q8_from_celsius(c) + rnd_q8(256);
            }
        f.q8[10][10] = q8_from_celsius(35.0f) + rnd_q8(128);
        f.q8[20][20] = q8_from_celsius(33.0f) + rnd_q8(128);
        f.q8[6][24] = f.q8[6][25] = f.q8[7][24] = f.q8[7][25] = q8_from_celsius(31.0f) + rnd_q8(128);
        f.ms = (uint32_t)(fr * 120); f.seq = (uint32_t)(fr + 1);

        algo_process_frame(&f, ALGO_MODE_AUTO, true);
    }
    uint8_t* grid2 = (uint8_t*)calloc(960 * 240 * 3, 1);
    for (int mode = 0; mode < 4; mode++) {
        algo_resample_into(g_q12, mode, kTurbo, img);
        for (int i = 0; i < 240 * 240; i++) rgb565_to_rgb(img[i], pbuf[mode] + i * 3);
        for (int y = 0; y < 240; y++)
            memcpy(grid2 + (y * 960 + mode * 240) * 3, pbuf[mode] + y * 240 * 3, 240 * 3);
    }
    bmp_write("compare_interp.bmp", 960, 240, grid2);
    free(grid); free(grid2);
    printf("wrote compare_modes.bmp (STD/AUTO/SMOOTH/HDR) and compare_interp.bmp (NEAREST/BICUBIC/EDGE+/EDGE PRO)\n");
    return 0;
}
