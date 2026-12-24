# QMI8658 acceleration chart

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Plot all three axes of the onboard QMI8658 accelerometer with LVGL.

## Hardware Required

ESP32-C6-Touch-AMOLED-2.06 board and a USB data cable.

## How to Run

Install the `esp32` board package listed in the [repository README](../../../../README.md) and set the Arduino IDE sketchbook location to [examples/arduino](../../) to load the bundled libraries. Apply these **Tools** settings, open [`04_LVGL_QMI8658_ui.ino`](04_LVGL_QMI8658_ui.ino) and upload it.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

Tilt the board to move the traces. The chart updates every 100 ms in mg and the serial monitor prints readings about once a second.

## Troubleshooting

If `QMI8658 unavailable` appears, check the startup log. The sketch tries address `0x6B` up to five times.
