# Heart-rate adaptive singing bowls

[中文](README.md) · [15-second demo with sound](docs/alternating.mp4) · [Wiring diagrams](docs/hardware/schematics.pdf) · [CAD](mechanical/README.md)

A fingertip pulse sensor sets the time between strikes on two brass bowls. In automatic mode, a higher pulse rate produces a **slower** rhythm. The prototype plays physical instruments, so each strike rings out naturally.

[![Watch the alternating strikes demo](docs/images/alternating.png)](docs/alternating.mp4)

In the clip, the speaker asks in Mandarin to alternate between bowls. The assistant confirms the change. Listen for the two different pitches.

## From pulse to sound

1. **Sense.** The STM32F407VET6 samples the MAX30102 fingertip signal and estimates beats per minute from peak intervals. After a valid reading, removing the finger leaves the last value on the OLED with a `HOLD` indicator.
2. **Schedule.** In automatic mode the controller limits the input to 50–120 BPM. Each beat per minute above 50 adds 15 ms to the base interval, with a 400 ms minimum. Manual mode uses a fixed interval of 400–2,000 ms.
3. **Strike.** A PCA9685 drives two MG90S servos on CH0 and CH1. Select left, right or alternating strikes and one of three intensity settings. The timer defaults to five minutes and accepts 1–15 minutes.

| Pulse | Interval with a 400 ms base | Time between strikes on the same bowl in alternating mode |
| --- | ---: | ---: |
| 50 BPM | 400 ms | 800 ms |
| 80 BPM | 850 ms | 1,700 ms |
| 120 BPM | 1,450 ms | 2,900 ms |

These are calculated targets. For example, at 80 BPM the sequence is left at 0 s, right at 0.85 s, then left at 1.70 s.

## Build and test

- **Main controller.** Generate the [CubeMX project](stm32/HeartRateServo.ioc) in a temporary directory with STM32Cube FW_F4 V1.26.2. Copy its Drivers directory into stm32/ and build the [Keil project](stm32/MDK-ARM/HeartRateServo.uvprojx) with Arm Compiler 6. Flash via ST-LINK. Keep the [custom application](stm32/Core/Src/HeartRateServo-main-uart-test.c) intact.
- **Voice controller.** Merge [the overlay](esp32/overlay/) into a clean checkout of [Xiaozhi at the pinned revision](https://github.com/78/xiaozhi-esp32/tree/add271f0c158a263211c61b8a0e2457b33390c6e). Use ESP-IDF 5.4.2 and the commands below from that checkout. Configure networking on the device. The voice interface uses Simplified Chinese.
- **Connections.** Cross STM32 PA9 (TX) to ESP32-S3 GPIO2 (RX) and GPIO1 (TX) to PA10 (RX), with shared ground and 115200 8N1. Check the [pin table](docs/hardware/pinout.csv). Keep servo power separate from 3.3 V logic. Start with the strikers clear of the bowls and check each channel at low intensity.

```sh
idf.py -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.bowl" set-target esp32s3
idf.py -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.bowl" build
```

## What we measured

In a separate fixed-interval recording with a 1 s target, ten strikes spanned 9.10 s. The nine intervals ranged from 0.95 to 1.05 s and averaged 1.011 s. Run `python tools/check_timing.py` at the repository root to reproduce the calculation from the [timestamps](docs/strike-times.csv).

The 50 ms analysis windows limit timing resolution. This short test does not establish long-term accuracy. Heart-rate accuracy and therapeutic effects have not been evaluated.

[Prototype history](CHANGELOG.md) · [Test notes in Chinese](docs/validation.md) · [Upstream license](esp32/overlay/LICENSE)
