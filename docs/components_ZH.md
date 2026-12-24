# 板级组件与应用组件

[English](components.md) | [简体中文](components_ZH.md)

## ESP-IDF

五个示例均使用 `waveshare/waveshare_boards` 0.3.9 中的 [esp32_c6_touch_amoled_2_06](https://github.com/waveshareteam/waveshare_boards/tree/v0.3.9/boards/esp32_c6_touch_amoled_2_06)。[公共总线组件](../examples/esp-idf/common/c6_bus/)固定使用 ESP Board Manager 0.7.6，并保留原软件的 I²C 电气设置。[电源监测示例](../examples/esp-idf/01_AXP2101/README_ZH.md)仅启动 `i2c_master`，通过 XPowersLib 读取电源状态。

[显示适配代码](../examples/esp-idf/common/c6_display.c)通过 `esp_lvgl_port` 2.9.3 将 `display_lcd` 和 `lcd_touch` 接入 LVGL 9.5.0。显示使用 100 行 RGB565 单缓冲、字节交换和偶数边界对齐。[启动器](../examples/esp-idf/03_esp-brookesia/README_ZH.md)自带 Brookesia 框架和 SquareLine 应用，请保留配套图片和字体。

板卡定义涵盖显示、触摸和相关总线。[运动示例](../examples/esp-idf/04_qmi8658/README_ZH.md)通过共享总线访问 QMI8658。[音频组件](../examples/esp-idf/05_Spec_Analyzer/components/analyzer_audio/)在同一总线上控制 ES8311 和 ES7210，并为频谱分析仪直接配置 I²S0。

## Arduino

[原生板级头文件](../examples/arduino/libraries/board_config/pin_config.h)映射共享引脚、屏幕尺寸、列偏移和两种触控芯片的地址，初始化由[随附驱动](../examples/arduino/libraries/)完成。各框架的时钟和触摸支持差异见[硬件连接](hardware_ZH.md)。
