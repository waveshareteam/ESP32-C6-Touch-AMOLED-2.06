# AXP2101 电源状态显示

[English](README.md) | [简体中文](README_ZH.md)

## 功能

在 AMOLED 屏幕上显示 AXP2101 温度、充电状态和电压读数。

## 硬件需求

ESP32-C6-Touch-AMOLED-2.06 开发板和 USB 数据线。如需查看电量，请接入配套电池。

## 怎么运行

按[仓库首页](../../../../README_ZH.md)的版本安装 `esp32` 开发板包，将 Arduino IDE 的项目文件夹位置设为 [examples/arduino](../../) 以加载随附库。在「工具」菜单选择下列设置，打开 [`05_LVGL_AXP2101_ADC_Data.ino`](05_LVGL_AXP2101_ADC_Data.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

电源数据每秒更新一次，检测到电池时额外显示电量百分比。

## 常见问题

触摸初始化失败五次后，草图会继续显示电源数据。若启动仍停滞，请以 115200 波特率查看串口日志，检查是否找不到 AXP2101。
