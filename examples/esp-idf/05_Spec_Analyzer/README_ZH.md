# 音频频谱分析仪

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 I²S 采集麦克风信号，使用 ESP-DSP 计算 1024 点快速傅里叶变换。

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

靠近麦克风说话，屏幕上的 64 根彩色频谱柱随声音变化。

## 常见问题

频谱柱不动时，请查看串口是否报告编解码器初始化或 I²S 读取错误。板载音频接口应使用 I²S0。
