# Board and application components

[English](components.md) | [简体中文](components_ZH.md)

## ESP-IDF

All five examples select [esp32_c6_touch_amoled_2_06](https://github.com/waveshareteam/waveshare_boards/tree/v0.3.9/boards/esp32_c6_touch_amoled_2_06) from `waveshare/waveshare_boards` 0.3.9. The [common bus component](../examples/esp-idf/common/c6_bus/) pins ESP Board Manager 0.7.6 and keeps the original I²C electrical settings. The [power monitor](../examples/esp-idf/01_AXP2101/) starts only `i2c_master` and uses XPowersLib.

The [display integration](../examples/esp-idf/common/c6_display.c) connects `display_lcd` and `lcd_touch` to LVGL 9.5.0 through `esp_lvgl_port` 2.9.3. It uses one 100-row RGB565 buffer, byte swapping and even-aligned updates. The [launcher](../examples/esp-idf/03_esp-brookesia/) includes its own Brookesia framework and SquareLine app. Keep the UI images and fonts with the project.

The board profile covers the display, touch and their buses. The [motion example](../examples/esp-idf/04_qmi8658/) uses the QMI8658 driver on the shared bus. The [audio component](../examples/esp-idf/05_Spec_Analyzer/components/analyzer_audio/) connects the ES8311 and ES7210 to that bus and configures I²S0 directly for the analyzer.

## Arduino

The [native board header](../examples/arduino/libraries/board_config/pin_config.h) maps the shared pins, display size, column offset and both touch addresses. The [bundled drivers](../examples/arduino/libraries/) handle initialization. See [hardware connections](hardware.md) for framework-specific clocks and touch support.
