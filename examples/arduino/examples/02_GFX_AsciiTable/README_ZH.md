# GFX 字符表

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用 Arduino_GFX 内置字体绘制字符表。

## 硬件需求

ESP32-C6-Touch-AMOLED-2.06 开发板和 USB 数据线。

## 怎么运行

按[仓库首页](../../../../README_ZH.md)的版本安装 `esp32` 开发板包，将 Arduino IDE 的项目文件夹位置设为 [examples/arduino](../../) 以加载随附库。在「工具」菜单选择下列设置，打开 [`02_GFX_AsciiTable.ino`](02_GFX_AsciiTable.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

黑底上显示白色字符，绿色列标和蓝色行标均为十六进制数。

## 常见问题

字符表只在启动时绘制一次，之后保持静止。
