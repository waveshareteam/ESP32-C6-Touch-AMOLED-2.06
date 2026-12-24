# ESP-Brookesia launcher

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Start the ESP-Brookesia launcher with a dark theme for the 410 × 502 display and the bundled SquareLine app.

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

The launcher shows a status bar and an app icon. Tap the icon to open the SquareLine interface.

## Troubleshooting

The status bar reads the system clock. The demo does not synchronize it over the network.
