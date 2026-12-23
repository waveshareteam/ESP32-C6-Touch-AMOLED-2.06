#pragma once

#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

// Apply the product's bus settings before initializing any devices.
esp_err_t c6_configure_i2c(void);
esp_err_t c6_get_i2c(i2c_master_bus_handle_t *bus);

#ifdef __cplusplus
}
#endif
