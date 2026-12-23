# Arduino 示例

[English](README.md) | [简体中文](README_ZH.md)

安装[仓库首页](../../README_ZH.md)列出的 Arduino-ESP32 版本。将 Arduino IDE 的项目文件夹位置设为本目录，以便加载[随附库](libraries/)。打开[草图](examples/)，按对应说明设置开发板选项。

请将 [lv_conf.h](libraries/lv_conf.h) 与 `lvgl` 目录放在同一级。[板级配置](libraries/board_config/pin_config.h)定义显示和触摸引脚。使用 Arduino CLI 时，从仓库根目录传入 `--libraries examples/arduino/libraries`，并使用 [product.json](../../.github/product.json) 中的 FQBN。

草图使用原生 Arduino-ESP32。板级头文件按[微雪板卡定义](https://github.com/waveshareteam/waveshare_boards/tree/v0.3.9/boards/esp32_c6_touch_amoled_2_06)映射引脚、屏幕尺寸、列偏移和 FT 地址。Arduino_GFX 和 Arduino_DriveBus 负责初始化，无需运行 ESP Board Manager 命令。触摸驱动差异见[硬件说明](../../docs/hardware_ZH.md)。
