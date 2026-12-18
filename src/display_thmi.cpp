#include <Arduino.h>
#include <LovyanGFX.hpp>
#include "pins_config.h"
#include "display_thmi.h"

class LGFX_THMI : public lgfx::LGFX_Device {
    lgfx::Panel_ST7789 _panel;
    lgfx::Bus_Parallel8 _bus;
    lgfx::Touch_XPT2046 _touch;

public:
    LGFX_THMI(void)
    {
        {
            auto cfg = _bus.config();
            cfg.port = 0;
            cfg.freq_write = 16000000;
            cfg.pin_wr = THMI_LCD_WR;
            cfg.pin_rd = -1;
            cfg.pin_rs = THMI_LCD_DC;
            cfg.pin_d0 = THMI_LCD_D0;
            cfg.pin_d1 = THMI_LCD_D1;
            cfg.pin_d2 = THMI_LCD_D2;
            cfg.pin_d3 = THMI_LCD_D3;
            cfg.pin_d4 = THMI_LCD_D4;
            cfg.pin_d5 = THMI_LCD_D5;
            cfg.pin_d6 = THMI_LCD_D6;
            cfg.pin_d7 = THMI_LCD_D7;
            _bus.config(cfg);
            _panel.setBus(&_bus);
        }
        {
            auto cfg = _panel.config();
            cfg.pin_cs = THMI_LCD_CS;
            cfg.pin_rst = THMI_LCD_RST;
            cfg.pin_busy = -1;
            cfg.panel_width = LCD_H_RES;
            cfg.panel_height = LCD_V_RES;
            cfg.offset_x = 0;
            cfg.offset_y = 0;
            cfg.offset_rotation = 0;
            cfg.dummy_read_pixel = 8;
            cfg.dummy_read_bits = 1;
            cfg.readable = false;
            cfg.invert = false;
            cfg.rgb_order = false;
            cfg.dlen_16bit = false;
            cfg.bus_shared = false;
            _panel.config(cfg);
        }
        {
            auto cfg = _touch.config();
            cfg.x_min = 300;
            cfg.x_max = 3900;
            cfg.y_min = 250;
            cfg.y_max = 3900;
            cfg.pin_int = -1; // Poll XPT2046 pressure over SPI directly
            cfg.bus_shared = false;
            cfg.offset_rotation = 0;
            cfg.spi_host = SPI3_HOST;
            cfg.freq = 1000000;
            cfg.pin_sclk = THMI_TP_SCLK;
            cfg.pin_mosi = THMI_TP_MOSI;
            cfg.pin_miso = THMI_TP_MISO;
            cfg.pin_cs = THMI_TP_CS;
            _touch.config(cfg);
            _panel.setTouch(&_touch);
        }
        setPanel(&_panel);
    }
};

static LGFX_THMI gfx;

void thmi_display_init(void)
{
    pinMode(THMI_PWR_EN, OUTPUT);
    digitalWrite(THMI_PWR_EN, HIGH);
    pinMode(THMI_PWR_ON, OUTPUT);
    digitalWrite(THMI_PWR_ON, HIGH);
    pinMode(THMI_LCD_BL, OUTPUT);
    digitalWrite(THMI_LCD_BL, HIGH);
    delay(20);

    pinMode(THMI_TP_IRQ, INPUT_PULLUP);
    gfx.init();
    gfx.setRotation(1); // Landscape 320x240
    gfx.setColorDepth(16);
    gfx.setSwapBytes(true);
    gfx.fillScreen(0x0000);
}

void thmi_draw_bitmap(int32_t x, int32_t y, int32_t w, int32_t h, const uint16_t *data)
{
    if (!data || w <= 0 || h <= 0) return;
    gfx.pushImage(x, y, w, h, data);
}

void thmi_set_flip180(bool flip)
{
    gfx.setRotation(flip ? 3 : 1);
}

bool thmi_get_touch(uint16_t *x, uint16_t *y)
{
    uint16_t tx = 0, ty = 0;
    if (gfx.getTouch(&tx, &ty)) {
        if (tx >= LCD_V_RES) tx = LCD_V_RES - 1;
        if (ty >= LCD_H_RES) ty = LCD_H_RES - 1;
        if (x) *x = tx;
        if (y) *y = ty;
        return true;
    }
    return false;
}
