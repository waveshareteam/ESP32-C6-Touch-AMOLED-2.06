# 固件

[English](README.md) | [简体中文](README_ZH.md)

以下文件均为 ESP32-C6-Touch-AMOLED-2.06 的合并镜像，起始地址为 `0x0`。请选择一个完整镜像，避免混用不同固件的分区。

| 文件 | 用途 |
| --- | --- |
| [ESP32-C6-Touch-AMOLED-2.06_FactoryOnly_20261029.bin](ESP32-C6-Touch-AMOLED-2.06_FactoryOnly_20261029.bin) | 恢复出厂演示 |
| [ESP32-C6-Touch-AMOLED-2.06_XiaoZhi_20251028.bin](ESP32-C6-Touch-AMOLED-2.06_XiaoZhi_20251028.bin) | 早期小智镜像，含小智 1.8.5 |

## 恢复出厂演示

擦除会清空板上数据，请先备份。用 USB 连接开发板，在下载目录打开终端，将 `PORT` 换成开发板的实际串口。

```sh
python -m pip install esptool
python -m esptool --chip esp32c6 --port PORT erase-flash
python -m esptool --chip esp32c6 --port PORT write-flash 0x0 ESP32-C6-Touch-AMOLED-2.06_FactoryOnly_20261029.bin
```

出厂固件源码暂未包含在本仓库中。
