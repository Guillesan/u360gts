#pragma once
#include <stdint.h>
#include <stdbool.h>

void thmi_display_init(void);
void thmi_draw_bitmap(int32_t x, int32_t y, int32_t w, int32_t h, const uint16_t *data);
void thmi_set_flip180(bool flip);
bool thmi_get_touch(uint16_t *x, uint16_t *y);
