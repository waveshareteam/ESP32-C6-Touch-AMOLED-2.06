# ESP-IDF 示例

[English](README.md) | [简体中文](README_ZH.md)

激活 ESP-IDF v6.1.1，保留与五个工程同级的 [common](common/) 目录，在所选示例目录打开终端。首次构建需要联网下载托管组件。

```sh
python -m pip install esp-bmgr-assist==0.8.4
idf.py bmgr -b esp32_c6_touch_amoled_2_06
idf.py set-target esp32c6 build
idf.py flash monitor
```

选板命令在 `components/gen_bmgr_codes/` 下生成本地配置。首次设置后，日常编译使用 `idf.py build` 即可。删除生成文件或更换板卡包后，请重新选板。

四个图形示例使用 LVGL 9.5.0。[电源监测示例](01_AXP2101/README_ZH.md)只启动 I²C 外设，不依赖 LVGL。显示、运动和音频的实现见[组件说明](../../docs/components_ZH.md)。
