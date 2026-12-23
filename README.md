<div align="center">
  <h1>ESP32-C6-Touch-AMOLED-2.06</h1>
  <p><strong>ESP32-C6 development board with a 2.06-inch 410 × 502 QSPI AMOLED touchscreen</strong></p>
  <p><strong>English</strong> | <a href="README_ZH.md">简体中文</a></p>
  <p>
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/actions/workflows/build.yml"><img alt="Build" src="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/actions/workflows/build.yml/badge.svg"></a>
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/releases/latest"><img alt="Latest Release" src="https://img.shields.io/github/v/release/waveshareteam/ESP32-C6-Touch-AMOLED-2.06"></a>
    <a href="LICENSE"><img alt="License" src="https://img.shields.io/github/license/waveshareteam/ESP32-C6-Touch-AMOLED-2.06"></a>
  </p>
  <p>
    <a href="https://www.waveshare.com/esp32-c6-touch-amoled-2.06.htm">🛒 Product</a> &middot;
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/releases/latest">📦 Firmware</a> &middot;
    <a href="examples/esp-idf/">🧩 ESP-IDF</a> &middot;
    <a href="examples/arduino/examples/">🔧 Arduino</a> &middot;
    <a href="https://docs.waveshare.com/ESP32-C6-Touch-AMOLED-2.06/">📖 Documentation</a>
  </p>
  <p><img src="docs/images/esp32-c6-touch-amoled-2.06.jpg" alt="ESP32-C6-Touch-AMOLED-2.06 development board" width="500"></p>
</div>

---

## ✨ Overview

This watch-style board combines a touch display, a motion sensor, a real-time clock and battery management. Start with a display test, then try a clock, a motion chart or a live audio spectrum.

| Feature | Device / interface |
| --- | --- |
| MCU | ESP32-C6, 32-bit RISC-V processor up to 160 MHz |
| Wireless | 2.4 GHz Wi-Fi 6, Bluetooth 5, Zigbee 3.0, and Thread |
| Memory | 16 MB Flash, no PSRAM |
| Display | 2.06-inch 410 × 502 QSPI AMOLED using CO5300 |
| Touch | I²C capacitive touch. See [controller support](docs/hardware.md) for each framework. |
| Power management | AXP2101 with battery charging support |
| Motion sensor | QMI8658 six-axis IMU |
| Real-time clock | PCF85063 |
| Audio | Onboard audio codec, microphone input, and speaker output |
| Board support | ESP Board Manager · [`esp32_c6_touch_amoled_2_06`](https://github.com/waveshareteam/waveshare_boards/tree/v0.3.9/boards/esp32_c6_touch_amoled_2_06) |

## 📦 Quick Start

1. Choose an example from the [latest release](https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/releases/latest). Download its `*-combined.zip` or, for releases that supply a single merged image, its `*-combined.bin`.
2. Back up the board, connect it over USB and install esptool with `python -m pip install esptool`.
3. For a ZIP, extract it and run `flash_combined.bat PORT` on Windows or `sh flash_combined.sh PORT` on Linux or macOS. For a standalone BIN, run `python -m esptool --chip esp32c6 --port PORT write-flash 0x0 FILE.bin`. Replace `PORT` and `FILE.bin` with the actual port and filename.
4. Reset the board if needed and check the expected result in the example README.

To restore the factory demo, download the file containing `FactoryOnly` from [firmware](firmware/).

## 🧪 Examples

### ESP-IDF

Follow the [board selection instructions](examples/esp-idf/) before building. The four graphical examples use LVGL 9.5.0.

| Example | Main feature |
| --- | --- |
| [01_AXP2101](examples/esp-idf/01_AXP2101/) | Inspect power rails, battery voltage and charging status over serial |
| [02_lvgl_demo_v9](examples/esp-idf/02_lvgl_demo_v9/) | Explore the LVGL 9 music player interface |
| [03_esp-brookesia](examples/esp-idf/03_esp-brookesia/) | Open a SquareLine app from the ESP-Brookesia launcher |
| [04_qmi8658](examples/esp-idf/04_qmi8658/) | Display three-axis acceleration as numbers |
| [05_Spec_Analyzer](examples/esp-idf/05_Spec_Analyzer/) | Visualize microphone input with a 64-bar spectrum |

### Arduino

| Example | Main feature |
| --- | --- |
| [01_HelloWorld](examples/arduino/examples/01_HelloWorld/) | Draw text at random positions and sizes |
| [02_GFX_AsciiTable](examples/arduino/examples/02_GFX_AsciiTable/) | Render a character table with Arduino_GFX |
| [03_LVGL_PCF85063_simpleTime](examples/arduino/examples/03_LVGL_PCF85063_simpleTime/) | Read the date and time from the onboard RTC |
| [04_LVGL_QMI8658_ui](examples/arduino/examples/04_LVGL_QMI8658_ui/) | Plot three-axis acceleration and log samples over USB |
| [05_LVGL_AXP2101_ADC_Data](examples/arduino/examples/05_LVGL_AXP2101_ADC_Data/) | Monitor power and charging on the AMOLED display |
| [06_LVGL_Arduino_v9](examples/arduino/examples/06_LVGL_Arduino_v9/) | Show elapsed time since startup with LVGL 9 |

The sketches use the [bundled libraries](examples/arduino/libraries/).

## 🛠️ Development Environment

| Framework | Version | Examples |
| --- | --- | ---: |
| ESP-IDF | `v6.1.1` | 5 |
| Arduino-ESP32 | `3.3.11` | 6 |

## 📚 Resources

- [V1.0 schematic](hardware/schematic/ESP32-C6-Touch-AMOLED-2.06-Schematic-V1.0.pdf) and [pin map](docs/hardware.md)
- [Board and application components](docs/components.md)
- [Product page](https://www.waveshare.com/esp32-c6-touch-amoled-2.06.htm)
- [Wiki](https://docs.waveshare.com/ESP32-C6-Touch-AMOLED-2.06/)

## 🤝 Support

- [Report a problem with an example](https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-2.06/issues/new/choose). Include the board revision, example, framework version and relevant logs.
- [Contact Waveshare support](https://service.waveshare.com/) for hardware, setup or order questions.

## 📄 License

[Apache License 2.0](LICENSE).
