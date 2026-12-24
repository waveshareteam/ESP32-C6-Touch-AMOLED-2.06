#pragma once

#include "lvgl.h"
#include "esp_lvgl_port.h"

#if LVGL_VERSION_MAJOR != 9
#error "The C6 display examples require LVGL 9"
#endif

#ifdef __cplusplus
extern "C" {
#endif

// Pass NULL for the default LVGL port task configuration.
esp_err_t c6_display_start(const lvgl_port_cfg_t *config);

#ifdef __cplusplus
}
#endif
