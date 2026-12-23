# LVGL 9 音乐播放器界面

[English](README.md) | [简体中文](README_ZH.md)

## 功能

在 AMOLED 触摸屏上运行 LVGL 音乐演示。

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

屏幕显示专辑封面和播放控件，轻触控件可查看界面变化。

## 常见问题

该示例只演示界面交互，未初始化音频播放。
