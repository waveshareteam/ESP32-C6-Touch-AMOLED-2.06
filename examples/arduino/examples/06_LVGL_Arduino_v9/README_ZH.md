# LVGL 9 运行时间显示

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用 RGB565 局部绘图缓冲区显示 LVGL 状态页。

## 硬件需求

ESP32-C6-Touch-AMOLED-2.06 开发板和 USB 数据线。

## 怎么运行

按[仓库首页](../../../../README_ZH.md)的版本安装 `esp32` 开发板包，将 Arduino IDE 的项目文件夹位置设为 [examples/arduino](../../) 以加载随附库。在「工具」菜单选择下列设置，打开 [`06_LVGL_Arduino_v9.ino`](06_LVGL_Arduino_v9.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

屏幕显示 `LVGL status`，下方的 `Uptime` 计数器每秒增加一次。

## 常见问题

触摸初始化失败时，串口会提示触摸不可用，计时仍会继续。
