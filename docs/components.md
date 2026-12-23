# Board and application components

[English](components.md) | [简体中文](components_ZH.md)

## ESP-IDF

The display examples use the [Waveshare board support package](https://components.espressif.com/components/waveshare/esp32_c6_touch_amoled_2_06). Each example declares its dependencies in `idf_component.yml`. The [power monitor](../examples/esp-idf/01_AXP2101/) uses the managed XPowersLib component directly.

Two applications also include local components.

- The [Brookesia project](../examples/esp-idf/03_esp-brookesia/) keeps a framework snapshot together with the SquareLine app, its fonts and images. Keep these files together when copying the example.
- The [spectrum analyzer](../examples/esp-idf/05_Spec_Analyzer/) uses [bsp_extra](../examples/esp-idf/05_Spec_Analyzer/components/bsp_extra/) to connect the board audio interface to the application. The board package defines `BSP_I2S_NUM`. This example requires I²S0.

## Arduino

Use the [bundled libraries](../examples/arduino/libraries/) as a set. The [pin definitions](../examples/arduino/libraries/board_config/pin_config.h) select the CO5300 display bus and shared I²C pins. The [LVGL configuration](../examples/arduino/libraries/lv_conf.h) belongs next to the library directory.
