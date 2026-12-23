# Arduino 示例

[English](README.md) | [简体中文](README_ZH.md)

安装[仓库首页](../../README_ZH.md)列出的 Arduino-ESP32 版本。将 Arduino IDE 的项目文件夹位置设为本目录，以便加载[随附库](libraries/)。打开[草图](examples/)，按对应说明设置开发板选项。

请将 [lv_conf.h](libraries/lv_conf.h) 与 `lvgl` 目录放在同一级。[板级配置](libraries/board_config/pin_config.h)定义显示和触摸引脚。使用 Arduino CLI 时，从仓库根目录传入 `--libraries examples/arduino/libraries`，并使用 [product.json](../../.github/product.json) 中的 FQBN。
