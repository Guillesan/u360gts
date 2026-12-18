#pragma once
// API publica de la UI LVGL 9.6.1 para LilyGO T-HMI (320x240).
#include <stdint.h>

void ui_lvgl_init(void);
void ui_lvgl_loop(void);
void ui_set_battery_mv(uint32_t mv);
