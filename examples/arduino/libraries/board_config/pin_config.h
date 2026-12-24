#pragma once

#define XPOWERS_CHIP_AXP2101

// Native Arduino mapping for waveshare_boards 0.3.9, esp32_c6_touch_amoled_2_06.
// The board check compares these values with the selected board and panel factory.
#define LCD_SDIO0 1
#define LCD_SDIO1 2
#define LCD_SDIO2 3
#define LCD_SDIO3 4
#define LCD_SCLK 0
#define LCD_CS 5
#define LCD_RESET 11
#define LCD_WIDTH 410
#define LCD_HEIGHT 502
#define LCD_COLUMN_OFFSET 22

// Both panel revisions share the same active-low reset and interrupt pins.
#define IIC_SDA 8
#define IIC_SCL 7
#define TP_INT 15
#define TP_RESET 10
#define TP_CST_I2C_ADDR 0x15
#define TP_FT_I2C_ADDR 0x38
