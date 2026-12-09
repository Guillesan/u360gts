#pragma once
#include <stdint.h>
#include <stdbool.h>

void thmi_display_init(void);
void thmi_push_framebuffer(const uint16_t *fb);
bool thmi_get_touch(uint16_t *x, uint16_t *y);
