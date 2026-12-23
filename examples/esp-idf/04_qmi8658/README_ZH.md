# QMI8658 加速度显示

[English](README.md) | [简体中文](README_ZH.md)

## 功能

读取 QMI8658 加速度计，通过 LVGL 显示三个轴的读数。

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

倾斜开发板，观察 X、Y、Z 三轴读数的变化，屏幕约每秒更新十次。

## 常见问题

传感器输出单位为 m/s²，界面中的单位误写为 m/s。
