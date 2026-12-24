# PCF85063 时钟

[English](README.md) | [简体中文](README_ZH.md)

## 功能

读取板载实时时钟，用 LVGL 显示日期和时间。

## 硬件需求

ESP32-C6-Touch-AMOLED-2.06 开发板和 USB 数据线。

## 怎么运行

按[仓库首页](../../../../README_ZH.md)的版本安装 `esp32` 开发板包，将 Arduino IDE 的项目文件夹位置设为 [examples/arduino](../../) 以加载随附库。在「工具」菜单选择下列设置，打开 [`03_LVGL_PCF85063_simpleTime.ino`](03_LVGL_PCF85063_simpleTime.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

屏幕约每秒刷新一次，上方显示时分秒，下方按日、月、年显示日期。

## 常见问题

草图只读取时钟，不设置时间。初始化失败时屏幕显示 `RTC unavailable`。
