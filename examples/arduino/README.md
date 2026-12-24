# Arduino examples

[English](README.md) | [简体中文](README_ZH.md)

Install the Arduino-ESP32 version listed on the [home page](../../README.md). Set the Arduino IDE sketchbook location to this directory so it can find the [bundled libraries](libraries/). Open a [sketch](examples/) and use the settings in its README.

Keep [lv_conf.h](libraries/lv_conf.h) alongside the `lvgl` directory. The [board configuration](libraries/board_config/pin_config.h) supplies the display and touch pins. When using Arduino CLI, pass `--libraries examples/arduino/libraries` from the repository root and use the FQBN in [product.json](../../.github/product.json).

The sketches run on native Arduino-ESP32. Their board header maps the pins, panel size, column offset and both touch addresses to the [Waveshare board definition](https://github.com/waveshareteam/waveshare_boards/tree/v0.3.9/boards/esp32_c6_touch_amoled_2_06). Arduino_GFX and Arduino_DriveBus initialize the devices. No ESP Board Manager command is required. Sketches 03–06 automatically detect [CST820B and FT6146](../../docs/hardware.md). Open the serial monitor at 115200 baud to see which controller responded.
