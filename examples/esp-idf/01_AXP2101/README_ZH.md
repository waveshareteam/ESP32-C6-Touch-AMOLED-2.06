# AXP2101 电源监测

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 I²C 读取 AXP2101 的各路供电电压和电池状态。

## 硬件需求

ESP32-C6-Touch-AMOLED-2.06 开发板和 USB 数据线。如需查看电量，请接入配套电池。

## 怎么运行

保留与本工程同级的 [common](../common/) 目录。激活[仓库首页](../../../README_ZH.md)列出的 ESP-IDF 环境，在本示例目录执行以下命令。

```sh
python -m pip install esp-bmgr-assist==0.8.4
idf.py bmgr -b esp32_c6_touch_amoled_2_06
idf.py set-target esp32c6 build flash monitor
```

## 预期现象

串口先列出各路稳压器配置，随后约每秒输出一次充电状态以及电池、USB 和系统电压。

## 常见问题

本示例仅通过串口输出，屏幕不显示内容。
