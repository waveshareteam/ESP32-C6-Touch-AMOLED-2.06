# 硬件连接

[English](hardware.md) | [简体中文](hardware_ZH.md)

下表列出示例配置及 [V1.0 原理图](../hardware/schematic/ESP32-C6-Touch-AMOLED-2.06-Schematic-V1.0.pdf)中的信号。ESP-IDF 选用 [esp32_c6_touch_amoled_2_06](https://github.com/waveshareteam/waveshare_boards/tree/v0.3.9/boards/esp32_c6_touch_amoled_2_06)，其中 1.0.0 是板卡定义的软件版本。触摸驱动路径以实际应答的控制器为准。

## 显示与触摸

| 功能 | ESP32-C6 GPIO |
| --- | ---: |
| AMOLED QSPI 时钟 | 0 |
| AMOLED QSPI 数据 0 | 1 |
| AMOLED QSPI 数据 1 | 2 |
| AMOLED QSPI 数据 2 | 3 |
| AMOLED QSPI 数据 3 | 4 |
| AMOLED 片选 | 5 |
| AMOLED 复位 | 11 |
| 触摸 I²C SDA | 8 |
| 触摸 I²C SCL | 7 |
| 触摸复位 | 10 |
| 触摸中断 | 15 |

两种框架均通过 SPI2 的四线模式驱动 410 × 502 的 CO5300，列偏移为 22。ESP-IDF 使用板卡包中的 SH8601 驱动，时钟为 40 MHz。Arduino_GFX 使用 CO5300 驱动，默认时钟为 80 MHz。

ESP-IDF 将 GPIO 10 拉低 20 ms，再拉高并等待 120 ms，先探测 CST820B 的 `0x15`，再探测 FT6146 的 `0x38`。这两个 7 位地址分别对应板卡定义中的 `0x2A` 和 `0x70`。触摸总线速率为 400 kHz，复位和中断均为低电平有效，坐标不交换、不镜像。

Arduino 草图 03–06 使用相同的复位时序和地址探测顺序。[触摸适配代码](../examples/arduino/libraries/board_config/board_touch.h)轮询 CST820B，在 GPIO 15 出现下降沿后读取 FT6146。串口监视器会显示识别结果。若连续五次初始化失败，草图会关闭触摸输入并继续运行。

## 共享 I²C 与运动传感器

| 功能 | ESP32-C6 GPIO |
| --- | ---: |
| 共享 I²C SDA | 8 |
| 共享 I²C SCL | 7 |
| QMI8658 中断 1 | 16 |
| QMI8658 中断 2 | 17 |

触摸控制器、AXP2101 PMU、QMI8658 IMU 和 RTC 共享开发板 I²C 总线。
串口版 AXP2101 示例以 100 kHz 访问 `0x34`，采用轮询，不使用 PMU 中断。运动示例轮询 `0x6B`，不使用两根中断线。

## 音频

| 功能 | ESP32-C6 GPIO | 相对于 ESP32-C6 的方向 |
| --- | ---: | --- |
| I²S MCLK | 19 | 输出 |
| I²S BCLK/SCLK | 20 | 输出 |
| 编解码器/ADC 数据（`ASDOUT`） | 21 | 输入 |
| I²S LRCK | 22 | 输出 |
| 编解码器 DAC 数据（`DSDIN`） | 23 | 输出 |
| 功放控制 | 6 | 输出 |

这些方向很重要：编解码器 `ASDOUT` 是进入 MCU 的数据，`DSDIN` 是 MCU
发出的播放数据。

频谱分析仪与触摸控制器共用 I²C，通过 I²S0 接收 ES7210 输入并向 ES8311 输出。GPIO 6 高电平使能功放。分析仪读取 16 kHz、16 位双声道采样数据。
