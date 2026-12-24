# Hardware connections

[English](hardware.md) | [简体中文](hardware_ZH.md)

The tables below describe the example settings and the signals in the [V1.0 schematic](../hardware/schematic/ESP32-C6-Touch-AMOLED-2.06-Schematic-V1.0.pdf). The ESP-IDF examples select [esp32_c6_touch_amoled_2_06](https://github.com/waveshareteam/waveshare_boards/tree/v0.3.9/boards/esp32_c6_touch_amoled_2_06). Its profile version 1.0.0 identifies the software definition. Use the detected controller to identify the touch path.

## Display and touch

| Function | ESP32-C6 GPIO |
| --- | ---: |
| AMOLED QSPI clock | 0 |
| AMOLED QSPI data 0 | 1 |
| AMOLED QSPI data 1 | 2 |
| AMOLED QSPI data 2 | 3 |
| AMOLED QSPI data 3 | 4 |
| AMOLED chip select | 5 |
| AMOLED reset | 11 |
| Touch I²C SDA | 8 |
| Touch I²C SCL | 7 |
| Touch reset | 10 |
| Touch interrupt | 15 |

Both frameworks drive a 410 × 502 CO5300 over SPI2 in quad mode with a 22-column offset. ESP-IDF uses the board pack's SH8601 driver and a 40 MHz clock. Arduino_GFX uses its CO5300 driver and defaults to 80 MHz.

ESP-IDF drives GPIO 10 low for 20 ms and high for 120 ms before probing CST820B at `0x15` and then FT6146 at `0x38`. These are the 7-bit equivalents of `0x2A` and `0x70` in the board definition. The touch bus runs at 400 kHz. Reset and interrupt are active low, with no axis swap or mirroring.

Arduino sketches 03–06 use the same reset timing and address order. The [touch helper](../examples/arduino/libraries/board_config/board_touch.h) polls CST820B and reads FT6146 after a falling edge on GPIO 15. The serial monitor shows the detected controller. If initialization fails five times, the sketch continues without touch input.

## Shared I²C and motion sensor

| Function | ESP32-C6 GPIO |
| --- | ---: |
| Shared I²C SDA | 8 |
| Shared I²C SCL | 7 |
| QMI8658 interrupt 1 | 16 |
| QMI8658 interrupt 2 | 17 |

The touch controller, AXP2101 PMU, QMI8658 IMU, and RTC share the board I²C bus.
The serial AXP2101 example polls `0x34` at 100 kHz without a PMU interrupt. The motion examples poll `0x6B` and leave the two interrupt lines unused.

## Audio

| Function | ESP32-C6 GPIO | Direction at ESP32-C6 |
| --- | ---: | --- |
| I²S MCLK | 19 | Output |
| I²S BCLK/SCLK | 20 | Output |
| Codec/ADC data (`ASDOUT`) | 21 | Input |
| I²S LRCK | 22 | Output |
| Codec DAC data (`DSDIN`) | 23 | Output |
| Power-amplifier control | 6 | Output |

These directions are important: the codec's `ASDOUT` signal is data into the MCU,
while `DSDIN` is playback data from the MCU.

The spectrum analyzer shares I²C with the touch controller and uses I²S0 for both the ES7210 input and ES8311 output. GPIO 6 enables the amplifier at a high level. The analyzer reads 16-bit stereo samples at 16 kHz.
