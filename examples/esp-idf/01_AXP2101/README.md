# AXP2101 power monitor

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Read the power rails and battery status from the AXP2101 over I²C.

## Hardware Required

ESP32-C6-Touch-AMOLED-2.06 board and a USB data cable. Connect a compatible battery to check its charge level.

## How to Run

Activate the ESP-IDF version listed in the [repository README](../../../README.md) and run this command in the example directory.

```sh
idf.py set-target esp32c6 build flash monitor
```

## Expected Result

The serial monitor lists the regulator settings, then reports charging status and battery, USB and system voltages about once a second.

## Troubleshooting

The example uses serial output only. A blank display is expected.
