# QMI8658 加速度曲线

[English](README.md) | [简体中文](README_ZH.md)

## 功能

用 LVGL 绘制板载 QMI8658 的三轴加速度曲线。

## 硬件需求

ESP32-C6-Touch-AMOLED-2.06 开发板和 USB 数据线。

## 怎么运行

按[仓库首页](../../../../README_ZH.md)的版本安装 `esp32` 开发板包，将 Arduino IDE 的项目文件夹位置设为 [examples/arduino](../../) 以加载随附库。在「工具」菜单选择下列设置，打开 [`04_LVGL_QMI8658_ui.ino`](04_LVGL_QMI8658_ui.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| USB CDC On Boot | Enabled |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

倾斜开发板可观察曲线变化。图表每 100 ms 更新一次，单位为 mg，串口约每秒输出一组数据。

## 常见问题

若屏幕显示 `QMI8658 unavailable`，请检查启动日志。草图最多尝试五次访问地址 `0x6B`。
