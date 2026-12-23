# AMOLED 文字显示

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用 Arduino_GFX 通过 QSPI 在屏幕上绘制文字。

## 硬件需求

ESP32-C6-Touch-AMOLED-2.06 开发板和 USB 数据线。

## 怎么运行

按[仓库首页](../../../../README_ZH.md)的版本安装 `esp32` 开发板包，将 Arduino IDE 的项目文件夹位置设为 [examples/arduino](../../) 以加载随附库。在「工具」菜单选择下列设置，打开 [`01_HelloWorld.ino`](01_HelloWorld.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

白底屏幕上先出现红色的 `Hello World!`，两秒后随机位置陆续出现大小和颜色各异的文字。

## 常见问题

若屏幕空白，请以 115200 波特率打开串口监视器，检查是否出现 `gfx->begin() failed!`。
