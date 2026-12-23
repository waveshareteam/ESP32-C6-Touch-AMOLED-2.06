# ESP-Brookesia 应用启动器

[English](README.md) | [简体中文](README_ZH.md)

## 功能

启动适配 410 × 502 屏幕的 ESP-Brookesia 深色主题界面，加载随示例提供的 SquareLine 应用。

## 硬件需求

ESP32-C6-Touch-AMOLED-2.06 开发板和 USB 数据线。

## 怎么运行

保留与本工程同级的 [common](../common/) 目录。激活[仓库首页](../../../README_ZH.md)列出的 ESP-IDF 环境，在本示例目录执行以下命令。

```sh
python -m pip install esp-bmgr-assist==0.8.4
idf.py bmgr -b esp32_c6_touch_amoled_2_06
idf.py set-target esp32c6 build flash monitor
```

## 预期现象

启动器显示状态栏和应用图标，点击图标可进入 SquareLine 界面。

## 常见问题

状态栏读取系统时间，本示例没有联网校时。
