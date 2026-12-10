# 基于 STM32 的心率自适应钵音系统

STM32F407VET6 通过 MAX30102 采集指尖信号并计算心率，通过 PCA9685 驱动 MG90S 敲击钵体。OLED 显示心率、实际敲击间隔和定时状态，ESP32-S3 上的小智通过串口接入敲击控制。

## 已实现功能

- 自动模式根据心率和基础间隔调整节奏。移开手指后保留最近有效心率，OLED 显示 `HOLD`，敲击继续。
- 手动模式使用固定敲击间隔。两个外接按键可在本机调节快慢、切换模式、设置定时和暂停或继续。
- 语音支持开始、暂停、继续和结束敲击，也可设置间隔、定时及三档舵机摆幅，并查询心率、当前间隔和剩余时间。
- 定时默认 5 分钟，可设 1～15 分钟。运行中通过语音重设时长会重新开始倒计时。到时 STM32 停止敲击，小智播报本轮结束。

## 接线

![STM32 心率监测与舵机接线图](docs/stm32-wiring.png)

[查看面包板孔位图](docs/breadboard-wiring.png)

总图对应 STM32、心率模块、OLED 和舵机。后续加入的按键和小智串口接法见下表。

| 功能 | 接线 |
| --- | --- |
| I²C 时钟和数据 | STM32 `PB6`（SCL）、`PB7`（SDA）并接 OLED、MAX30102 和 PCA9685 |
| 外接按键 | 快键接 `PB0` 和 `GND`，慢键接 `PB1` 和 `GND` |
| STM32 → ESP32-S3 | `PA9`（TX）→ `GPIO2`（RX） |
| ESP32-S3 → STM32 | `GPIO1`（TX）→ `PA10`（RX） |
| 串口参考地 | STM32 `GND` ↔ ESP32-S3 `GND`，串口参数为 115200、8N1 |

PCA9685 的 `VCC` 接 3.3 V 逻辑电源，`V+` 接 5 V 舵机电源，各模块共地。MG90S 接 `CH0`。

## 工程和复现

### STM32

1. 用 STM32CubeMX 安装 `STM32Cube FW_F4 V1.26.2`。可在单独的临时目录打开 [HeartRateServo.ioc](stm32/HeartRateServo.ioc) 并生成代码，再把生成的 `Drivers/` 目录复制到本仓库的 `stm32/` 下。
2. 用 Keil MDK 打开 [HeartRateServo.uvprojx](stm32/MDK-ARM/HeartRateServo.uvprojx)。原项目使用 Arm Compiler 6 和 `Keil.STM32F4xx_DFP 2.17.1`。
3. 编译工程，通过 ST-LINK 下载到 STM32。应用入口是 [HeartRateServo-main-uart-test.c](stm32/Core/Src/HeartRateServo-main-uart-test.c)。若需再次生成外设初始化代码，请在临时目录生成，再合并需要的外设改动。

### ESP32-S3 小智

`esp32/overlay/` 保存钵音联动所需的源文件。上游是 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32/tree/add271f0c158a263211c61b8a0e2457b33390c6e)，使用 [MIT 许可证](esp32/overlay/LICENSE)。

1. 检出链接中的上游提交。将 `esp32/overlay/main/` 的内容按原路径复制到上游工程的 `main/` 中。
2. 使用 ESP-IDF 5.4.2 和 ESP32-S3 目标，选择 `bread-compact-wifi-lcd` 板型与 `ST7789 240×240` 屏幕配置。
3. 在上游工程的 `main/assets/common/` 放入自备的 Ogg Opus 播报音频，命名为 `bowl_session_finished.ogg`，然后构建。本仓库的语音联动复现需要这份音频。

## 演示与调试记录

放手指测出 BPM，观察自动敲击。移开手指，检查 `HOLD` 和当前节奏。让小智把间隔改成 1.2 秒，确认 `INT` 更新，再设定 1 分钟并观察到时停止和播报。

定时曾出现可复现的问题。设为 5 分钟并运行 30 秒后，通过语音改设 8 分钟，旧版只显示 7 分 30 秒。修正版收到有效的 `TIME` 指令时清零已用时间，实机复测从 8 分钟重新开始。
