idf_component_register(
    PRIV_REQUIRES c6_bus brookesia_core brookesia_app_squareline_demo
    SRCS "main.cpp" "../../common/c6_display.c"
    INCLUDE_DIRS "." "../../common")

target_compile_options(${COMPONENT_LIB} PUBLIC -Wno-missing-field-initializers)

# Select LVGL itself, which has a different component name from esp_lvgl_port.
idf_component_get_property(LVGL_LIB lvgl__lvgl COMPONENT_LIB)
target_compile_options(${LVGL_LIB} PUBLIC -Wno-attributes PRIVATE -Wno-error=cpp)
