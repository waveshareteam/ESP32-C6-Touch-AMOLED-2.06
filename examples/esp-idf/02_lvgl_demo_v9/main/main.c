#include "esp_err.h"
#include "lvgl.h"
#include "c6_display.h"
#include "lv_demos.h"

void app_main(void)
{

    ESP_ERROR_CHECK(c6_display_start(NULL));

    lvgl_port_lock(0);

    lv_demo_music();
    // lv_demo_benchmark();
    // lv_demo_widgets();

    lvgl_port_unlock();
}
