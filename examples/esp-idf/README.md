# ESP-IDF examples

[English](README.md) | [简体中文](README_ZH.md)

Activate ESP-IDF v6.1.1, keep the [common sources](common/) beside the five projects and open a terminal in the chosen example directory. The first build needs network access for the component registry.

```sh
python -m pip install esp-bmgr-assist==0.8.4
idf.py bmgr -b esp32_c6_touch_amoled_2_06
idf.py set-target esp32c6 build
idf.py flash monitor
```

Board selection generates local files in `components/gen_bmgr_codes/`. After the initial setup, use `idf.py build` for normal rebuilds. Run board selection again after removing generated files or changing the board package.

The four graphical examples use LVGL 9.5.0. The [power monitor](01_AXP2101/) starts only the I²C peripheral and does not use LVGL. See [component details](../../docs/components.md) for the display, motion and audio paths.
