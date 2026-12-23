# QMI8658 acceleration display

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Read the QMI8658 accelerometer and display three axes with LVGL.

## Hardware Required

ESP32-C6-Touch-AMOLED-2.06 board and a USB data cable.

## How to Run

Keep [common](../common/) beside this project. Activate the [listed ESP-IDF release](../../../README.md) and run these commands in the example directory.

```sh
python -m pip install esp-bmgr-assist==0.8.4
idf.py bmgr -b esp32_c6_touch_amoled_2_06
idf.py set-target esp32c6 build flash monitor
```

## Expected Result

Tilt the board and watch the X, Y and Z readings change about ten times a second.

## Troubleshooting

The sensor is configured for m/s² even though the labels show m/s.
