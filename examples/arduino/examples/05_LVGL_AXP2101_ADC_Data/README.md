# AXP2101 power dashboard

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Show AXP2101 temperature, charging status and voltage readings on the AMOLED display.

## Hardware Required

ESP32-C6-Touch-AMOLED-2.06 board and a USB data cable. Connect a compatible battery to check its charge level.

## How to Run

Install the `esp32` board package listed in the [repository README](../../../../README.md) and set the Arduino IDE sketchbook location to [examples/arduino](../../) to load the bundled libraries. Apply these **Tools** settings, open [`05_LVGL_AXP2101_ADC_Data.ino`](05_LVGL_AXP2101_ADC_Data.ino) and upload it.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

Power readings refresh once a second. The battery percentage appears when a battery is detected.

## Troubleshooting

The dashboard continues without touch after five failed attempts. If startup stalls, check the 115200-baud serial log for an AXP2101 detection error.
