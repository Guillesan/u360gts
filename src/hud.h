#pragma once
#include <stdint.h>
#include "lcd/st7701_lcd.h"
#include "touch/gt911_touch.h"

void hud_init(st7701_lcd *lcd);
void hud_update(st7701_lcd *lcd, gt911_touch *touch);
