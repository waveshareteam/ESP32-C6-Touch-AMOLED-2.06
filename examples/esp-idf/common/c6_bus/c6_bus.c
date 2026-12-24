#include "c6_bus.h"
#include "esp_board_manager.h"
#include "esp_board_periph.h"
#include "esp_check.h"
#include "sdkconfig.h"

#ifndef CONFIG_ESP_BOARD_ESP32_C6_TOUCH_AMOLED_2_06
#error "Select esp32_c6_touch_amoled_2_06 with idf.py bmgr before building"
#endif

esp_err_t c6_configure_i2c(void)
{
    void *config = NULL;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_periph_config("i2c_master", &config),
                        "c6_bus", "Missing I2C configuration");
    i2c_master_bus_config_t bus = *(const i2c_master_bus_config_t *)config;
    // Keep the original software defaults. The Board Manager generator otherwise
    // enables internal pull-ups, selects priority 1 and filters seven clock cycles.
    bus.flags.enable_internal_pullup = false;
    bus.intr_priority = 0;
    bus.glitch_ignore_cnt = 0;
    return esp_board_periph_override_config("i2c_master", &bus, sizeof(bus));
}

esp_err_t c6_get_i2c(i2c_master_bus_handle_t *bus)
{
    void *handle = NULL;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_periph_handle("i2c_master", &handle),
                        "c6_bus", "I2C bus unavailable");
    *bus = handle;
    return ESP_OK;
}
