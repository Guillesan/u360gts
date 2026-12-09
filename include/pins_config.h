#pragma once

// LilyGO T-HMI (ESP32-S3R8 + ST7789 8-bit parallel + XPT2046 SPI)
#define LCD_H_RES       240
#define LCD_V_RES       320

#define THMI_PWR_EN     10
#define THMI_PWR_ON     14
#define THMI_BAT_ADC    5

#define THMI_LCD_D0     48
#define THMI_LCD_D1     47
#define THMI_LCD_D2     39
#define THMI_LCD_D3     40
#define THMI_LCD_D4     41
#define THMI_LCD_D5     42
#define THMI_LCD_D6     45
#define THMI_LCD_D7     46
#define THMI_LCD_WR     8
#define THMI_LCD_CS     6
#define THMI_LCD_DC     7
#define THMI_LCD_RST    -1
#define THMI_LCD_BL     38

#define THMI_TP_SCLK    1
#define THMI_TP_MOSI    3
#define THMI_TP_MISO    4
#define THMI_TP_CS      2
#define THMI_TP_IRQ     9
