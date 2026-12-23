# Arduino examples

[English](README.md) | [简体中文](README_ZH.md)

Install the Arduino-ESP32 version listed on the [home page](../../README.md). Set the Arduino IDE sketchbook location to this directory so it can find the [bundled libraries](libraries/). Open a [sketch](examples/) and use the settings in its README.

Keep [lv_conf.h](libraries/lv_conf.h) alongside the `lvgl` directory. The [board configuration](libraries/board_config/pin_config.h) supplies the display and touch pins. When using Arduino CLI, pass `--libraries examples/arduino/libraries` from the repository root and use the FQBN in [product.json](../../.github/product.json).
