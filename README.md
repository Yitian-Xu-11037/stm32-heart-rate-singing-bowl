# 心律禅音 · 心率自适应智能颂钵系统

[English](README.en.md) · [观看 15 秒实机演示（含原声）](docs/alternating.mp4) · [答辩版更新记录](CHANGELOG.md)

![中间是木质控制箱，两侧是带悬线敲头的颂钵](docs/images/prototype.png)

把手指放在传感器上，系统根据脉搏改变两次敲击之间的等待时间。取得有效读数后，移开手指也能继续聆听。两只颂钵由舵机实际敲响，扬声器负责语音反馈。

[功能介绍](docs/features.pdf) · [操作手册](docs/user-guide.pdf) · [模块资料](docs/modules.pdf) · [测试记录](docs/validation.md) · [结构模型](mechanical/README.md)

## 从脉搏到敲击

![双控制器及传感器、语音和执行模块之间的数据流](docs/images/architecture.png)

STM32F407VET6 通过 MAX30102 采集指尖信号并计算心率，通过 PCA9685 驱动两只 MG90S 敲击左右两只钵。OLED 显示心率、控制器设定的敲击间隔、定时状态和双钵模式，ESP32-S3 上的小智通过串口接入敲击控制。

以基础间隔 400 毫秒为例，心率为 80 次/分时，目标间隔为 400 + (80 − 50) × 15 = 850 毫秒。左右交替时，左钵敲响后等 0.85 秒敲右钵，再等 0.85 秒敲左钵。因此，同一只钵每 1.7 秒响一次。

## 已实现功能

- 自动模式根据心率和基础间隔调整节奏。移开手指后保留最近有效心率，OLED 显示 `HOLD`，敲击继续。
- 手动模式使用固定敲击间隔。两个外接按键可在本机调节快慢、切换模式、设置定时和暂停或继续。
- 语音支持开始、暂停、继续和结束敲击，也可设置间隔、定时及三档舵机摆幅，并查询心率、当前间隔和剩余时间。
- 支持只敲左边、只敲右边和左右交替。长按快键后松开可切换模式，OLED 分别显示 `L`、`R`、`ALT`。小智也能切换和查询当前模式。
- 两只舵机共用敲击间隔和轻、中、重三档摆幅设定。交替模式下，两只舵机按顺序敲击。
- 定时默认 5 分钟，可设 1～15 分钟。运行中通过语音重设时长会重新开始倒计时。到时 STM32 停止敲击，小智播报本轮结束。

## 接线

双钵样机的接线分为两页。图中带星号的外设电源需要对照实物确认。搭建前请先阅读下方供电说明。

[双钵主控与舵机](docs/hardware/stm32-dual.svg) · [小智、音频与彩屏](docs/hardware/esp32-audio.svg) · [完整 PDF](docs/hardware/schematics.pdf) · [引脚表 CSV](docs/hardware/pinout.csv)

早期单钵版留档：[原型接线](docs/stm32-wiring.png) · [面包板孔位](docs/breadboard-wiring.png)

| 功能 | 接线 |
| --- | --- |
| I²C 时钟和数据 | STM32 `PB6`（SCL）、`PB7`（SDA）并接 OLED、MAX30102 和 PCA9685 |
| 外接按键 | 快键接 `PB0` 和 `GND`，慢键接 `PB1` 和 `GND` |
| STM32 → ESP32-S3 | `PA9`（TX）→ `GPIO2`（RX） |
| ESP32-S3 → STM32 | `GPIO1`（TX）→ `PA10`（RX） |
| 串口参考地 | STM32 `GND` ↔ ESP32-S3 `GND`，串口参数为 115200、8N1 |
| 左右舵机 | 左 MG90S 接 PCA9685 `CH0`，右 MG90S 接 `CH1`。每只舵机的信号、电源、地分别接通道的 `PWM`、`V+`、`GND` |

PCA9685 的 `VCC` 接 3.3 V 逻辑电源，`V+` 接能带动两只舵机的稳压 5 V 电源，各模块共地。原理图记录了样机从开发板取电的测试接法，尚未验证峰值电流余量。复现时建议单独给舵机供电，先断开开发板到 V+ 的正极线，避免并接两路电源。

## 工程和复现

### STM32

1. 用 STM32CubeMX 安装 `STM32Cube FW_F4 V1.26.2`。可在单独的临时目录打开 [HeartRateServo.ioc](stm32/HeartRateServo.ioc) 并生成代码，再把生成的 `Drivers/` 目录复制到本仓库的 `stm32/` 下。
2. 用 Keil MDK 打开 [HeartRateServo.uvprojx](stm32/MDK-ARM/HeartRateServo.uvprojx)。原项目使用 Arm Compiler 6 和 `Keil.STM32F4xx_DFP 2.17.1`。
3. 编译工程，通过 ST-LINK 下载到 STM32。应用入口是 [HeartRateServo-main-uart-test.c](stm32/Core/Src/HeartRateServo-main-uart-test.c)。若需再次生成外设初始化代码，请在临时目录生成，再合并需要的外设改动。

### ESP32-S3 小智

`esp32/overlay/` 保存钵音联动所需的源文件。上游是 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32/tree/add271f0c158a263211c61b8a0e2457b33390c6e)，使用 [MIT 许可证](esp32/overlay/LICENSE)。

1. 检出上面的固定提交，把本仓库 [overlay](esp32/overlay/) 的内容按相对路径合并到上游工程根目录，保留上游其余文件。
2. 在已配置 ESP-IDF 5.4.2 的终端中，从干净的上游工作目录构建。预设选用 ESP32-S3、bread-compact-wifi-lcd、ST7789 240×240 和简体中文。

```sh
idf.py -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.bowl" set-target esp32s3
idf.py -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.bowl" build
```

3. [结束提示音](esp32/overlay/main/assets/common/bowl_session_finished.ogg) 已随覆盖文件提供，内容为“本轮敲击已结束”。替换时保留原文件名和单声道 16 kHz Opus 编码配置。网络配置按上游说明在设备上完成。

## 演示与调试记录

首次调双钵时，先让敲杆远离钵壁，设为轻档，再依次对小智说「只敲左边」「只敲右边」「左右交替敲」，观察回位并核对 OLED 上的 `L`、`R`、`ALT`。两侧动作平顺后再摆回钵体，调整敲点。

放手指测出 BPM，观察自动敲击。移开手指，检查 `HOLD` 和当前节奏。让小智把间隔改成 1.2 秒，确认 `INT` 更新，再设定 1 分钟并观察到时停止和播报。

定时曾出现可复现的问题。设为 5 分钟并运行 30 秒后，通过语音改设 8 分钟，旧版只显示 7 分 30 秒。修正版收到有效的 `TIME` 指令时清零已用时间，实机复测从 8 分钟重新开始。


![左右交替演示画面](docs/images/alternating.png)

固定间隔设为 1 秒时，一段录音中 10 次钵声跨度为 9.10 秒，9 个间隔平均约 1.01 秒。[查看测量方法、原始时间标记和局限](docs/validation.md)。本项目验证嵌入式交互与机械控制，尚未开展心率精度对照或治疗效果研究。
