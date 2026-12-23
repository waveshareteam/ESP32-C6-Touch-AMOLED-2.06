#pragma once

#include "esp_lvgl_port.h"

#ifdef __cplusplus
extern "C" {
#endif

// Pass NULL for the default LVGL port task configuration.
esp_err_t c6_display_start(const lvgl_port_cfg_t *config);

#ifdef __cplusplus
}
#endif
