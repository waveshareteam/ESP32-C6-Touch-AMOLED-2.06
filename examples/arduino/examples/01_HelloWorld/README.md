# Hello World on AMOLED

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Draw text with Arduino_GFX over the QSPI display bus.

## Hardware Required

ESP32-C6-Touch-AMOLED-2.06 board and a USB data cable.

## How to Run

Install the `esp32` board package listed in the [repository README](../../../../README.md) and set the Arduino IDE sketchbook location to [examples/arduino](../../) to load the bundled libraries. Apply these **Tools** settings, open [`01_HelloWorld.ino`](01_HelloWorld.ino) and upload it.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

Red `Hello World!` text appears on a white background. After two seconds, more greetings appear at random positions in different sizes and colors.

## Troubleshooting

If the screen stays blank, check the serial monitor at 115200 baud for `gfx->begin() failed!`.
