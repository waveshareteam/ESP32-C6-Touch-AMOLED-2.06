# 板级组件与应用组件

[English](components.md) | [简体中文](components_ZH.md)

## ESP-IDF

显示示例使用[微雪板级支持包](https://components.espressif.com/components/waveshare/esp32_c6_touch_amoled_2_06)。各示例通过 `idf_component.yml` 声明依赖。[电源监测示例](../examples/esp-idf/01_AXP2101/README_ZH.md)直接使用托管的 XPowersLib 组件。

以下两个工程还包含本地组件。

- [Brookesia 工程](../examples/esp-idf/03_esp-brookesia/README_ZH.md)保留了框架快照和 SquareLine 应用。复制示例时，请一并保留配套的字体和图片。
- [频谱分析仪](../examples/esp-idf/05_Spec_Analyzer/README_ZH.md)通过 [bsp_extra](../examples/esp-idf/05_Spec_Analyzer/components/bsp_extra/) 连接板载音频接口与应用。板级支持包定义了 `BSP_I2S_NUM`，本示例需要使用 I²S0。

## Arduino

请配套使用[随附库](../examples/arduino/libraries/)。[板级引脚配置](../examples/arduino/libraries/board_config/pin_config.h)定义 CO5300 显示总线和共享 I²C 引脚。[LVGL 配置文件](../examples/arduino/libraries/lv_conf.h)应与库目录放在同一级。
