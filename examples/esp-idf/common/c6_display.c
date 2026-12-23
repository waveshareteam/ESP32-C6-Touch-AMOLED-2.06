#include "c6_display.h"
#include "c6_bus.h"
#include "dev_display_lcd.h"
#include "dev_lcd_touch.h"
#include "esp_board_manager.h"
#include "esp_check.h"

static const char *TAG = "c6_display";

static void align_update_area(lv_event_t *event)
{
    // The CO5300 accepts pairs of rows and columns, starting at even coordinates.
    lv_area_t *area = lv_event_get_param(event);
    area->x1 &= ~1;
    area->y1 &= ~1;
    area->x2 |= 1;
    area->y2 |= 1;
}

esp_err_t c6_display_start(const lvgl_port_cfg_t *config)
{
    const lvgl_port_cfg_t defaults = ESP_LVGL_PORT_INIT_CONFIG();
    ESP_RETURN_ON_ERROR(c6_configure_i2c(), TAG, "Configure I2C");
    ESP_RETURN_ON_ERROR(esp_board_manager_init(), TAG, "Initialize board");

    void *device = NULL;
    void *settings = NULL;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_config("display_lcd", &settings), TAG, "LCD config");
    const dev_display_lcd_config_t *lcd = settings;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle("display_lcd", &device), TAG, "LCD handle");
    const dev_display_lcd_handles_t *panel = device;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle("lcd_touch", &device), TAG, "Touch handle");
    const dev_lcd_touch_handles_t *touch = device;

    ESP_RETURN_ON_ERROR(lvgl_port_init(config ? config : &defaults), TAG, "Start LVGL");
    const lvgl_port_display_cfg_t display_config = {
        .io_handle = panel->io_handle,
        .panel_handle = panel->panel_handle,
        .buffer_size = lcd->lcd_width * 100U,
        .hres = lcd->lcd_width,
        .vres = lcd->lcd_height,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {
            .sw_rotate = true,
            .swap_bytes = true,
        },
    };
    lv_display_t *display = lvgl_port_add_disp(&display_config);
    ESP_RETURN_ON_FALSE(display, ESP_ERR_NO_MEM, TAG, "Register LCD");
    lv_display_add_event_cb(display, align_update_area, LV_EVENT_INVALIDATE_AREA, NULL);

    const lvgl_port_touch_cfg_t touch_config = {
        .disp = display,
        .handle = touch->touch_handle,
    };
    ESP_RETURN_ON_FALSE(lvgl_port_add_touch(&touch_config), ESP_FAIL, TAG, "Register touch");
    // The board's QSPI panel sequence already sets brightness to 100%.
    return ESP_OK;
}
