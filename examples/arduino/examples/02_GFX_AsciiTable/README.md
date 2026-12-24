# GFX character table

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Draw a character grid with the built-in Arduino_GFX font.

## Hardware Required

ESP32-C6-Touch-AMOLED-2.06 board and a USB data cable.

## How to Run

Install the `esp32` board package listed in the [repository README](../../../../README.md) and set the Arduino IDE sketchbook location to [examples/arduino](../../) to load the bundled libraries. Apply these **Tools** settings, open [`02_GFX_AsciiTable.ino`](02_GFX_AsciiTable.ino) and upload it.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

White characters appear on a black background with green column labels and blue row labels in hexadecimal.

## Troubleshooting

The grid is drawn once at startup and stays on screen.
