<div align="center">
  <h1>ESP32-C6-Touch-AMOLED-2.06</h1>
  <p><strong>搭载 2.06 英寸 410 × 502 QSPI AMOLED 触摸屏的 ESP32-C6 开发板</strong></p>
  <p><a href="README.md">English</a> | <strong>简体中文</strong></p>
  <p>
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/actions/workflows/build.yml"><img alt="构建" src="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/actions/workflows/build.yml/badge.svg"></a>
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/releases/latest"><img alt="最新版本" src="https://img.shields.io/github/v/release/waveshareteam/ESP32-C6-Touch-AMOLED-2.06"></a>
    <a href="LICENSE"><img alt="许可证" src="https://img.shields.io/github/license/waveshareteam/ESP32-C6-Touch-AMOLED-2.06"></a>
  </p>
  <p>
    <a href="https://www.waveshare.com/esp32-c6-touch-amoled-2.06.htm">🛒 产品</a> &middot;
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/releases/latest">📦 固件</a> &middot;
    <a href="examples/esp-idf/">🧩 ESP-IDF</a> &middot;
    <a href="examples/arduino/examples/">🔧 Arduino</a> &middot;
    <a href="https://docs.waveshare.net/ESP32-C6-Touch-AMOLED-2.06/">📖 文档</a>
  </p>
  <p><img src="docs/images/esp32-c6-touch-amoled-2.06.jpg" alt="ESP32-C6-Touch-AMOLED-2.06 开发板" width="500"></p>
</div>

---

## ✨ 概述

这款手表形态的开发板集成了触摸屏、运动传感器、实时时钟和电池管理芯片。可以先用文字示例检查显示，再体验时钟、运动曲线或实时音频频谱。

| 功能 | 器件 / 接口 |
| --- | --- |
| MCU | ESP32-C6，最高 160 MHz 的 32 位 RISC-V 处理器 |
| 无线连接 | 2.4 GHz Wi-Fi 6、Bluetooth 5、Zigbee 3.0 和 Thread |
| 存储 | 16 MB Flash，无 PSRAM |
| 显示 | 2.06 英寸 410 × 502 QSPI AMOLED，CO5300 控制器 |
| 触摸 | 通过 I²C 自动识别 [CST820B 或 FT6146](docs/hardware_ZH.md) |
| 电源管理 | AXP2101，支持电池充电 |
| 运动传感器 | QMI8658 六轴 IMU |
| 实时时钟 | PCF85063 |
| 音频 | 板载音频编解码器、麦克风输入和扬声器输出 |
| 板级支持 | ESP Board Manager · [`esp32_c6_touch_amoled_2_06`](https://github.com/waveshareteam/waveshare_boards/tree/v0.3.9/boards/esp32_c6_touch_amoled_2_06) |

## 📦 快速开始

1. 在[最新发布](https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/releases/latest)中选择示例，下载对应的 `*-combined.zip`。如果该版本直接提供合并镜像，请下载 `*-combined.bin`。
2. 备份板上数据，用 USB 连接开发板，运行 `python -m pip install esptool` 安装烧录工具。
3. 如果下载的是 ZIP，解压后在 Windows 运行 `flash_combined.bat PORT`，在 Linux 或 macOS 运行 `sh flash_combined.sh PORT`。如果是独立 BIN，运行 `python -m esptool --chip esp32c6 --port PORT write-flash 0x0 FILE.bin`。请将 `PORT` 和 `FILE.bin` 换成实际串口和文件名。
4. 如果开发板没有自动重启，请手动复位，并对照示例说明检查运行结果。

恢复出厂演示时，请在 [firmware](firmware/) 目录下载文件名带 `FactoryOnly` 的文件。

## 🧪 示例

### ESP-IDF

请先按[选板说明](examples/esp-idf/README_ZH.md)配置 ESP Board Manager。四个图形示例使用 LVGL 9.5.0。

| 示例 | 主要功能 |
| --- | --- |
| [01_AXP2101](examples/esp-idf/01_AXP2101/README_ZH.md) | 在串口查看各路供电电压、电池电压和充电状态 |
| [02_lvgl_demo_v9](examples/esp-idf/02_lvgl_demo_v9/README_ZH.md) | 体验 LVGL 9 音乐播放器界面 |
| [03_esp-brookesia](examples/esp-idf/03_esp-brookesia/README_ZH.md) | 从 ESP-Brookesia 启动器打开 SquareLine 应用 |
| [04_qmi8658](examples/esp-idf/04_qmi8658/README_ZH.md) | 显示三轴加速度读数 |
| [05_Spec_Analyzer](examples/esp-idf/05_Spec_Analyzer/README_ZH.md) | 用 64 根频谱柱显示麦克风采集的声音 |

### Arduino

| 示例 | 主要功能 |
| --- | --- |
| [01_HelloWorld](examples/arduino/examples/01_HelloWorld/README_ZH.md) | 在随机位置绘制不同大小的文字 |
| [02_GFX_AsciiTable](examples/arduino/examples/02_GFX_AsciiTable/README_ZH.md) | 用 Arduino_GFX 绘制字符表 |
| [03_LVGL_PCF85063_simpleTime](examples/arduino/examples/03_LVGL_PCF85063_simpleTime/README_ZH.md) | 读取并显示板载实时时钟的日期和时间 |
| [04_LVGL_QMI8658_ui](examples/arduino/examples/04_LVGL_QMI8658_ui/README_ZH.md) | 绘制三轴加速度曲线并通过 USB 输出数据 |
| [05_LVGL_AXP2101_ADC_Data](examples/arduino/examples/05_LVGL_AXP2101_ADC_Data/README_ZH.md) | 在屏幕上查看电源和充电状态 |
| [06_LVGL_Arduino_v9](examples/arduino/examples/06_LVGL_Arduino_v9/README_ZH.md) | 使用 LVGL 9 显示开机时长 |

草图使用的库位于 [examples/arduino/libraries](examples/arduino/libraries/)。

## 🛠️ 开发环境

| 开发框架 | 版本 | 示例数 |
| --- | --- | ---: |
| ESP-IDF | `v6.1.1` | 5 |
| Arduino-ESP32 | `3.3.11` | 6 |

## 📚 资料

- [V1.0 原理图](hardware/schematic/ESP32-C6-Touch-AMOLED-2.06-Schematic-V1.0.pdf)和[引脚表](docs/hardware_ZH.md)
- [板级组件与应用组件](docs/components_ZH.md)
- [产品页](https://www.waveshare.com/esp32-c6-touch-amoled-2.06.htm)
- [中文 Wiki](https://docs.waveshare.net/ESP32-C6-Touch-AMOLED-2.06/)

## 🤝 支持

遇到硬件、安装或示例问题，请联系[微雪技术支持](https://docs.waveshare.net/ESP32-C6-Touch-AMOLED-2.06/Technical-Support/)。反馈示例问题时，请提供硬件版本、示例名、框架版本和相关日志。

## 📄 许可证

本仓库采用 [Apache License 2.0](LICENSE)。
