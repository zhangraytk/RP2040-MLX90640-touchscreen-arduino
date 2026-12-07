#pragma once

// ST7789 configuration from the upstream RP2040 board documentation.
#define USER_SETUP_ID 18
#define ST7789_DRIVER
#define TFT_WIDTH 240
#define TFT_HEIGHT 280
#define CGRAM_OFFSET
#define TFT_RGB_ORDER TFT_RGB

#define TFT_CS 9
#define TFT_DC 8
#define TFT_RST -1
#define TFT_MOSI 7
#define TFT_SCLK 6

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_FONT6
#define LOAD_FONT7
#define LOAD_FONT8
#define LOAD_GFXFF
#define SMOOTH_FONT
#define RP2040_PIO_SPI
#define RP2040_DMA
#define SPI_FREQUENCY 40000000
#define SUPPORT_TRANSACTIONS
