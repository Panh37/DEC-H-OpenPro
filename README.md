# DEC-H OpenPro

海曼 HTPA32x32d 口袋热成像仪（Umeko DEC-H）的开源固件增强版：在免费开源固件基础上加入电压显示、双三次/保边插值、分块 CLAHE、无快门 NUC、双边细节层、伪彩切换、串口命令行与上位机图传等功能，**无需激活**。

- 适用设备：Umeko DEC-H（海曼 HTPA32x32d，RP2040，ST7789 280×240 圆角屏，CST816T 触摸）
- 当前版本：**v6.2**（预编译固件：`prebuilt/DEC-H_OpenPro_v6.2.uf2`）
- 上游项目：[umeiko/rpi2040-heimann-htpa32x32d-touchscreen](https://github.com/umeiko/rpi2040-heimann-htpa32x32d-touchscreen)（GPLv3）
- 硬件开源：[立创开源平台 Umeko-DEC-H](https://oshwhub.com/umekoko/hai-man-htpa-chao-mi-ni-re-cheng-xiang-yi)

## 功能概览

**成像算法（全部在 32×32 原始温度场上完成，放大之前）**

1. **Q8 温度场**：驱动查表双线性插值保留小数部分（0.1K×256，约 0.004°C 步进），不再提前截断到 0.1°C
2. **运动自适应时域滤波**：静止区域强降噪，温差 >0.8°C 半更新、>2°C 立即跟随
3. **无快门固定图案噪声校正（NUC）**：估计每像素相对邻域的长期偏差并扣除（限幅 ±0.2°C）；仅在画面静止且非真实边缘时学习
4. **双边细节层增强**：`out = base + (orig − base) × 增益`，基底为 3×3 保边滤波（温差 ≥0.3°C 不跨边混合）
5. **AGC 范围**：1%/99% 分位裁剪 + 最小跨度保护 + EMA 时间平滑
6. **4×4 分块 CLAHE**：每块 128 bin 直方图、对比度限幅、tile 间双线性混合、逐帧 1/8 平滑，强度随温差自动调节
7. **插值**：`EDGE+`（Catmull-Rom + 中心 2×2 范围钳制，默认）/ `BICUBIC` / `NEAREST`
8. **9 种伪彩**：CLASSIC、TURBO（默认）、HOT、VIRIDIS、INFERNO、WHITE HOT、IRONBOW、ARCTIC、BLACK HOT

**系统功能**

- 右侧 20px 点阵信息栏：MAX / MIN / AVG / 电量 % / 电池电压
- 光标模式：固定选点 / 自动追踪最高温 / 隐藏
- 4 种图像模式：STANDARD / AUTO GAIN（默认）/ SMOOTH / HDR
- 串口 CLI + 二进制图传：`HTA1` 帧（32×32 float 温度 + max/min/avg/电压 + CRC，4125 字节），附 `tools/htpa_receiver.py`
- 开机极客风 CLI 自检日志：CPU 频率、芯片 ID、可用堆、电池、探头 I2C ACK / EEPROM ID / 表号、触摸 ACK、编译时间等真实信息
- 稳定性：核心 1 心跳 + 阶段诊断，核心 0 看门狗 8 秒无心跳自动重启并记录卡死阶段（开机 OSD `STALL REC: xx`）
- 开机默认：最高亮度、EDGE+、AUTO GAIN、追踪最高温、TURBO、摄氏度；运行期间不写 Flash

## 按键与手势

| 操作 | 功能 |
|---|---|
| 上右侧拍摄键 短按 | 暂停 / 恢复画面（暂停显示 `PAUSE`） |
| 上右侧拍摄键 长按 | 插值切换：`NEAREST → BICUBIC → EDGE+`（OSD 提示） |
| down 短按 | 光标模式：`NORMAL → TRACK MAX → OFF` |
| down 长按 | 图像模式：`STANDARD → AUTO GAIN → SMOOTH → HDR` |
| 屏幕上下滑动 | 切换伪彩（OSD 显示名称） |
| 长按并拖动触摸 | 调节背光亮度 |

## 串口命令（USB CDC，115200）

| 命令 | 说明 |
|---|---|
| `?` | 帮助 |
| `i` | 固件 / 电池 / 温度 / 算法状态 |
| `d` | 核心 1 心跳、循环计数、卡死阶段记录 |
| `o` / `o 0..2` | 插值切换 / 指定 NEAREST、BICUBIC、EDGE+ |
| `g` | 图像模式循环 STANDARD / AUTO GAIN / SMOOTH / HDR |
| `c 0..8` | 伪彩；`b 5..255` 背光；`u` ℃/℉ |
| `n` / `z` | NUC 开关 / 清零偏置表重新学习 |
| `f` / `s` | 单帧图传 / 4Hz 连续图传 |
| `v` | 电池电压 |
| `r` | 重启进入 `RPI-RP2` 下载模式 |

图传接收脚本：

```bash
pip install pyserial
python tools/htpa_receiver.py COM3 --save frames
```

## 编译

环境：Arduino CLI + [arduino-pico](https://github.com/earlephilhower/arduino-pico) **3.9.3**，库 `TFT_eSPI@2.5.43`。

```bash
arduino-cli core install rp2040:rp2040@3.9.3
arduino-cli lib install "TFT_eSPI@2.5.43"
```

把 `docs/TFT_eSPI_User_Setup.h` 复制覆盖为 TFT_eSPI 库目录下的 `User_Setup.h`（ST7789、240×280、无 CS、PIO SPI + DMA、40MHz）。

```bash
arduino-cli compile \
  --fqbn "rp2040:rp2040:rpipico:flash=2097152_1048576,freq=250,opt=Optimize3" \
  --output-dir out main
```

- 必须使用 **Raspberry Pi Pico (`rpipico`)** 板型：Generic RP2040 的 boot2 与本机 Flash 不兼容，会黑屏无 USB
- 250MHz、`-O3`、2MB Flash / 1MB FS；输出 `out/main.ino.uf2`

## 刷机

1. 电源开关拨到**关**，等 2 秒
2. 按住右下角 **down（清除光标）** 不放
3. 打开电源开关（屏幕不亮即进入下载模式）
4. 连 USB，出现 `RPI-RP2` 盘后松开 down，把 `.uf2` 拖入盘根目录，自动重启即完成

设备正常运行时也可发送串口命令 `r` 直接进入下载模式。

回退：刷上游/官方 `dec_h_lite.uf2` 或任意历史版本 UF2。

## 目录结构

```
main/                  固件源码（Arduino sketch，main.ino + src/）
  src/draw.h           渲染与图像增强管线（时域滤波 / NUC / 细节层 / CLAHE / 插值 / 信息栏 / OSD）
  src/colormap.h       9 种 180 项 RGB565 伪彩表
  src/shared_val.h     全局状态、布局、版本号、诊断变量
  src/device/          屏幕、触摸、按键、电池、串口 CLI、开机日志
  src/probe/           海曼 HTPA32x32 驱动（查表测温、EEPROM 校准、Q8 输出）
tools/htpa_receiver.py 上位机串口图传接收脚本
docs/使用说明.md        详细功能说明与串口协议
docs/TFT_eSPI_User_Setup.h  TFT_eSPI 板级配置
prebuilt/              预编译 UF2（v6.2）
```

## 与上游的主要差异

- 驱动 `calculate_pixel_temp()` 增加 Q8 温度输出 `data_q8`，`data_pixel` 保持兼容
- 新增整套显示增强管线（NUC、双边细节层、分块 CLAHE、范围 EMA、EDGE+ 插值）
- 新增串口 CLI / HTA1 图传 / 核心 1 心跳与看门狗自动恢复 / 开机自检日志
- 修复上游 `button_init()` 未调用导致按键引脚悬空随机触发的问题
- 布局改为 240×240 热图居中 + 右侧 20px 点阵信息栏
- 移除 JPG 开机 logo，改为实时硬件信息 CLI 启动日志

## 许可与致谢

- 本项目基于 [umeiko/rpi2040-heimann-htpa32x32d-touchscreen](https://github.com/umeiko/rpi2040-heimann-htpa32x32d-touchscreen) 修改，沿用 **GPLv3** 许可（见 `LICENSE`）
- 海曼 HTPA 驱动与校准算法来自 Heimann Sensor 公开应用资料
- 预编译固件按原样提供，刷机风险自负
