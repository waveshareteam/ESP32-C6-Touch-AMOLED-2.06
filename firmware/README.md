# Firmware

[English](README.md) | [简体中文](README_ZH.md)

These are complete ESP32-C6-Touch-AMOLED-2.06 images for address `0x0`. Download one image and keep its partition layout intact.

| File | Purpose |
| --- | --- |
| [ESP32-C6-Touch-AMOLED-2.06_FactoryOnly_20261029.bin](ESP32-C6-Touch-AMOLED-2.06_FactoryOnly_20261029.bin) | Restore the factory demo |
| [ESP32-C6-Touch-AMOLED-2.06_XiaoZhi_20251028.bin](ESP32-C6-Touch-AMOLED-2.06_XiaoZhi_20251028.bin) | Earlier XiaoZhi image, including XiaoZhi 1.8.5 |

## Restore the factory demo

Back up any data you need. The erase step removes all data on the board. Connect the board via USB, open a terminal in the download folder and replace `PORT` with the board's serial port.

```sh
python -m pip install esptool
python -m esptool --chip esp32c6 --port PORT erase-flash
python -m esptool --chip esp32c6 --port PORT write-flash 0x0 ESP32-C6-Touch-AMOLED-2.06_FactoryOnly_20261029.bin
```

The factory firmware source is not currently included in this repository.
