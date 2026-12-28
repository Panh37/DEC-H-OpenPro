# DEC-H OpenPro

海曼 HTPA32x32d 口袋热成像仪（Umeko DEC-H）的开源固件增强版：在免费开源固件基础上加入电压显示、EDGE+/EDGE PRO 保边插值、自适应 CLAHE、局部运动约束 NUC、双边细节层、运动补偿时域降噪、伪彩切换、串口命令行与上位机图传等功能，**无需激活**。

- 适用设备：Umeko DEC-H（海曼 HTPA32x32d，RP2040，ST7789 280×240 圆角屏，CST816T 触摸）
- 当前版本：**v6.5**（预编译固件：`prebuilt/DEC-H_OpenPro_v6.5.uf2`；仓库同时保留 `v6.4` / `v6.3` / `v6.2` 历史 UF2）
- 上游项目：[umeiko/rpi2040-heimann-htpa32x32d-touchscreen](https://github.com/umeiko/rpi2040-heimann-htpa32x32d-touchscreen)（GPLv3）
- 硬件开源：[立创开源平台 Umeko-DEC-H](https://oshwhub.com/umekoko/hai-man-htpa-chao-mi-ni-re-cheng-xiang-yi)

> ⚠️ v6.3~v6.5 为连续深度重构版本，已通过主机模拟回归测试（v6.5 共 504 项断言全部通过），但**尚未烧录实机验证**；已实机验证的稳定版为 `prebuilt/DEC-H_OpenPro_v6.2.uf2`。v6.4/v6.5 的修复与优化说明见 [`docs/v6.4_修改说明与测试报告.md`](docs/v6.4_修改说明与测试报告.md) 与 [`docs/v6.5_修改说明与测试报告.md`](docs/v6.5_修改说明与测试报告.md)。

## 功能概览

**成像算法（v6.5，全部在完整 32×32 原始温度场上完成，放大之前）**

1. **Q8 温度场**：驱动查表插值保留小数部分（0.1K×256，约 0.004°C 步进）；LUT 行索引/列边界、VDD 补偿、坏点翻转修复（`>=512`）与 Q8 坏点修复均按原厂资料修正
2. **实时噪声估计 + 自适应时域滤波**：中位数/MAD 噪声估计（空间噪声保护、排除无效像元）；AUTO/HDR 死区 1.5×~3.5×噪声、SMOOTH 2×~4×噪声
3. **空间联合运动检测**：空间残差图 3 帧历史 + 当前强残差 + 原始帧差同号同向 + 连续 4 帧直线同号轨迹，确认移动的紧凑热点/冷点后新位置立即跟随、旧位置立即清除（高噪声 1°C 移动热点保留 0.359→0.559°C）
4. **轻量级运动补偿时域降噪（MCTF）**：±2 像元 25 位移候选、16×16 稀疏采样、去均值截断 SAD、最佳/次佳置信度、平坦场景拒绝；成功则对齐历史场，失败回退普通 EMA
5. **无快门 NUC**：局部 5×5 场景活动约束 + 持续热点保护计数器，只有确认不同场景内容经过同一像元才学习；NUC 开贯通整条视觉链，关闭立即停用但保留历史偏置（`z` 清零）
6. **差值双边滤波 + 置信度细节增强**：差值双边基底消除溢出，细节增益随残差/噪声置信度自适应（AUTO 64 / SMOOTH 0 / HDR 144）
7. **双层动态范围（AGC）**：最低 9 / 最高 9 有效值 + 最小跨度保护 + 非对称跟随（扩张 1/2、收缩 1/8），三区间 32 位定点映射
8. **4×4 分块 CLAHE**：32×32 分 16 个 8×8 tile、32 bin 直方图（仅可信像元并按有效样本数归一化）、tile 间双线性混合、3:1 时间平滑；权重按每 tile 局部信噪比自适应（平坦高噪声≈3%，清晰/高动态区最高 62.5%）
9. **无效像元处理**：不参与噪声估计/时域滤波/NUC/双边/CLAHE/动态范围统计；视觉场仅用可信邻域做显示修复，屏幕左下角显示 `CLIP n` 饱和/无效提示，测量帧与统计不受影响
10. **插值（4 种）**：`EDGE+`（默认，Catmull-Rom + 2×2 范围钳制）/ `BICUBIC`（可分离双三次）/ `NEAREST` / `EDGE PRO`（32×32 预计算 4 方向梯度与置信度，沿可信边缘方向插值，孤立热点回退 EDGE+ 保峰值）
11. **9 种伪彩**：CLASSIC、TURBO（默认）、HOT、VIRIDIS、INFERNO、WHITE HOT、IRONBOW、ARCTIC、BLACK HOT

**系统功能**

- 双核架构：核心 0 负责传感器采集、串口 CLI、图传，核心 1 负责显示与交互；三缓冲 `ThermalFrame` + 硬件自旋锁交换整帧，测温与视觉、伪彩、插值完全解耦
- 非阻塞采集状态机（BLIND→PTAT→VDD）：EOC 轮询带单块截止时间、整帧最大采集跨度限制（超限整帧丢弃）、真实采样时间戳；PTAT/VDD 特殊字校验（全 0/0xFFFF/离散度/历史跳变）与部分窗口平均；BLIND 电偏置 Q8 定点平滑（α=1→1/2→1/8，整体漂移 1/4）
- 稳定性：核心 1 心跳 + 阶段诊断，核心 0 看门狗 8 秒无心跳自动重启并记录卡死阶段（开机 OSD `STALL REC: xx`）；预热 20 秒无有效帧进入明确 `PROB_DEGRADED` 降级状态并后台重试；错误计数 `uint32` 不回绕，连续错误仅在完整帧发布成功后清零
- 事件驱动渲染：仅新帧、UI 变化或 OSD 到期时重绘，单次 `pushImageDMA` 推送整幅 240×240 RGB565
- 右侧 20px 点阵信息栏：MAX / MIN / AVG / 电量 % / 电池电压，温度无效显示 `--`
- 光标模式：固定选点 / 自动追踪最高温 / 隐藏
- 4 种图像模式：STANDARD / AUTO GAIN（默认）/ SMOOTH / HDR
- 串口 CLI + 非阻塞二进制图传：`HTA1` 帧（32×32 float 温度 + max/min/avg/电压 + CRC，4125 字节），发送期间 CLI 文本自动延迟到帧间隙，避免打断二进制帧；附 `tools/htpa_receiver.py`
- 热循环 32 位化：双边/时域/NUC/动态范围/温度 LUT/PixC/VDD 预计算去除 64 位乘除（固件中 64 位辅助调用点 105→29）
- 开机极客风 CLI 自检日志：CPU 频率、芯片 ID、可用堆、电池、探头 I2C ACK / EEPROM ID / 表号、触摸 ACK、编译时间等真实信息
- 开机默认：最高亮度、EDGE+、AUTO GAIN、追踪最高温、TURBO、摄氏度；运行期间不写 Flash

## 按键与手势

| 操作 | 功能 |
|---|---|
| 上右侧拍摄键 短按 | 暂停 / 恢复画面（暂停显示 `PAUSE`） |
| 上右侧拍摄键 长按 | 插值切换：`NEAREST → BICUBIC → EDGE+ → EDGE PRO`（OSD 提示） |
| down 短按 | 光标模式：`NORMAL → TRACK MAX → OFF` |
| down 长按 | 图像模式：`STANDARD → AUTO GAIN → SMOOTH → HDR` |
| 屏幕上下滑动 | 切换伪彩（OSD 显示名称） |
| 长按并拖动触摸 | 调节背光亮度 |

## 串口命令（USB CDC，115200）

| 命令 | 说明 |
|---|---|
| `?` | 帮助 |
| `i` | 固件 / 标定 / 触摸 / 电池 / 温度 / 算法状态（含降级警告） |
| `d` | 核心 1 心跳、循环计数、卡死阶段、帧率/耗时/错误计数/噪声/电偏置平滑系数 `blind_a` 等完整诊断 |
| `o` / `o 0..3` | 插值切换 / 指定 NEAREST、BICUBIC、EDGE+、EDGE PRO |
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
- v6.5 编译资源：Flash 约 253KB（24%），静态 RAM 约 210KB（82%，剩余约 46KB）；若实机 RAM 紧张见 v6.5 报告中的削减建议

## 刷机

1. 电源开关拨到**关**，等 2 秒
2. 按住右下角 **down（清除光标）** 不放
3. 打开电源开关（屏幕不亮即进入下载模式）
4. 连 USB，出现 `RPI-RP2` 盘后松开 down，把 `.uf2` 拖入盘根目录，自动重启即完成

设备正常运行时也可发送串口命令 `r` 直接进入下载模式。

回退：刷上游/官方 `dec_h_lite.uf2` 或 `prebuilt/` 中任意历史版本 UF2（v6.2 已实机验证）。

## 目录结构

```
main/                    固件源码（Arduino sketch，main.ino + src/）
  src/comm_bus.h         三缓冲 ThermalFrame、自旋锁、UI 命令邮箱、UiStatus 与诊断变量（错误计数 uint32）
  src/thermal_algo.h     视觉增强链（噪声估计 / 时域滤波 / 空间联合运动检测 / MCTF / NUC / 双边细节 / 无效像元处理 / 动态范围 / 自适应 CLAHE / 可分离双三次 / EDGE+ / EDGE PRO）
  src/hta1.h             HTA1 4125 字节图传帧打包、CRC 与非阻塞发送状态机
  src/draw.h             事件驱动渲染（读取 ThermalFrame、信息栏、光标、OSD、CLIP 提示）
  src/colormap.h         9 种 180 项 RGB565 伪彩表
  src/shared_val.h       全局状态、布局、版本号、诊断接口（4 种插值名称）
  src/device/            屏幕、触摸、按键、电池、串口 CLI（延迟输出防图传交错）、开机日志
  src/probe/             海曼 HTPA32x32 驱动（非阻塞采集状态机、超时/跨度/特殊字校验、EEPROM 校准、Q8 测温、BLIND Q8 平滑）
tools/htpa_receiver.py   上位机串口图传接收脚本
tests/                   主机模拟回归测试（Arduino/Wire 桩、504 项断言、对比图生成）
docs/使用说明.md          详细功能说明与串口协议
docs/TFT_eSPI_User_Setup.h  TFT_eSPI 板级配置
docs/v6.4_修改说明与测试报告.md  v6.4：审查问题 1/2/9/10/11/12 修复与 EDGE PRO
docs/v6.5_修改说明与测试报告.md  v6.5：审查问题 3~8 修复（BLIND/特殊字/超时/降级/运动检测/MCTF）
docs/images/             v6.5 合成场景对比图
prebuilt/                预编译 UF2（v6.5 / v6.4 / v6.3 / v6.2）
```

## 测试

主机模拟回归测试位于 `tests/`，独立于固件编译，不需要硬件：

```bash
sh tests/run_tests.sh
# 等价于：
# g++ -std=c++17 -O2 -DHOST_SIM -I stubs -I ../main/src -I ../main/src/probe test_main.cpp -o test_main.exe
```

- 自建 Arduino / Wire 桩，模拟 EEPROM 0x50 与 HTPA32x32d（BLIND/PTAT/VDD、EOC、状态位、短读与错误注入）
- 52 组测试共 **504 项断言**：Q8 测温、LUT 边界、VDD 斜率、坏点修复、统计、BLIND 电偏置 Q8 平滑、特殊字校验与部分窗口平均、超时/整帧跨度、连续错误恢复、NUC 局部运动约束与热点保护、无效像元全链路排除、自适应 CLAHE、可分离双三次/EDGE+/EDGE PRO 逐像素比对（172,800 像素）、空间联合运动检测与 MCTF、三缓冲并发 20,000 帧零撕裂、HTA1 CRC 与 Python 接收端一致
- 合成噪声 RMS（v6.5）：AUTO 0.1721°C / SMOOTH 0.1127°C / HDR 0.1871°C（输入 0.2823°C）
- 1°C 单像元热点逐帧移动（0.566°C RMS 高噪声）：AUTO 0.754°C / SMOOTH 0.559°C / HDR 0.799°C，旧位置残留 0.145~0.171°C（v6.3 基线 0.551/0.359/0.591，残留 0.205~0.250°C）
- MCTF 平移纹理 60 帧：50/50 帧识别到正确位移，跟踪 RMSE 0.2495°C（关闭对照 0.2965°C）；静态纹理与平坦噪声 0 误触发
- 结果：`PASS=504 FAIL=0`；测试程序会在当前目录写出 `last_packet.bin`（一帧 HTA1 示例）

合成场景下的模式与插值对比（`tests/gen_visual.cpp` 生成）：

![图像模式对比](docs/images/mode_compare.png)

![插值对比](docs/images/interp_compare.png)

## 与上游的主要差异

- 驱动重写为非阻塞采集状态机：Q8 温度查表、VDD 补偿、坏点翻转修复等按原厂公式修正；特殊字校验、部分窗口平均、单块超时/整帧跨度丢弃、真实采样时间戳、BLIND 电偏置 Q8 定点平滑
- 新增独立视觉算法模块（噪声估计、自适应时域滤波、空间联合运动检测、MCTF、局部运动约束 NUC、差值双边+置信度细节、无效像元全链路排除、双层动态范围、局部 SNR 自适应 CLAHE、可分离双三次、EDGE+、EDGE PRO）
- 新增三缓冲 + 自旋锁跨核通信、UI 命令邮箱、事件驱动渲染与单次 DMA 整屏推送
- 新增串口 CLI / 非阻塞 HTA1 图传（CLI 文本延迟输出防帧内交错）/ 核心 1 心跳与看门狗自动恢复 / 开机自检日志 / 传感器降级状态
- 修复上游 `button_init()` 未调用导致按键引脚悬空随机触发的问题；触摸驱动重写（7 字节校验、坐标映射、长按亮度、手势去重）
- 布局改为 240×240 热图居中 + 右侧 20px 点阵信息栏
- 移除 JPG 开机 logo，改为实时硬件信息 CLI 启动日志

## 许可与致谢

- 本项目基于 [umeiko/rpi2040-heimann-htpa32x32d-touchscreen](https://github.com/umeiko/rpi2040-heimann-htpa32x32d-touchscreen) 修改，沿用 **GPLv3** 许可（见 `LICENSE`）
- 海曼 HTPA 驱动与校准算法来自 Heimann Sensor 公开应用资料
- 预编译固件按原样提供，刷机风险自负
