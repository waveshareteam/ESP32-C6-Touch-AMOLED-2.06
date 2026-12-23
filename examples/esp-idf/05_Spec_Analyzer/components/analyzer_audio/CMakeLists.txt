idf_component_register(SRCS "src/analyzer_audio.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_i2s
                       PRIV_REQUIRES c6_bus esp_driver_gpio)
