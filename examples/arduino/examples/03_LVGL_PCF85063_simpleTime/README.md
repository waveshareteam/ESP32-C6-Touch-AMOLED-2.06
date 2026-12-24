# PCF85063 clock

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Read the onboard real-time clock and show the date and time with LVGL.

## Hardware Required

ESP32-C6-Touch-AMOLED-2.06 board and a USB data cable.

## How to Run

Install the `esp32` board package listed in the [repository README](../../../../README.md) and set the Arduino IDE sketchbook location to [examples/arduino](../../) to load the bundled libraries. Apply these **Tools** settings, open [`03_LVGL_PCF85063_simpleTime.ino`](03_LVGL_PCF85063_simpleTime.ino) and upload it.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

The display updates about once a second, showing hours, minutes and seconds above the date in day-month-year order.

## Troubleshooting

The sketch reads the existing clock without setting it. If initialization fails, the display shows `RTC unavailable`.
