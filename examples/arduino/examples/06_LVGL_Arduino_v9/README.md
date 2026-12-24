# LVGL 9 uptime display

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Use a partial RGB565 draw buffer to show an LVGL status screen.

## Hardware Required

ESP32-C6-Touch-AMOLED-2.06 board and a USB data cable.

## How to Run

Install the `esp32` board package listed in the [repository README](../../../../README.md) and set the Arduino IDE sketchbook location to [examples/arduino](../../) to load the bundled libraries. Apply these **Tools** settings, open [`06_LVGL_Arduino_v9.ino`](06_LVGL_Arduino_v9.ino) and upload it.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

The `LVGL status` screen shows an `Uptime` counter that advances once per second.

## Troubleshooting

The counter still runs if touch initialization fails. A serial message indicates when touch is unavailable.
