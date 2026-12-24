# Audio spectrum analyzer

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Capture microphone input over I²S and compute a 1,024-point FFT with ESP-DSP.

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

Speak near the microphone. The 64 colored bars on the screen change with the sound.

## Troubleshooting

If the bars stay still, check the serial log for codec initialization or I²S read errors. Keep the board audio interface on I²S0.
