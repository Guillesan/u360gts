#pragma once
// Cabecera interna compartida entre ui_lvgl.cpp y ui_pages.cpp (LilyGO T-HMI 320x240).
#include <lvgl.h>
#include <stdint.h>

// Dimensiones logicas (landscape 320x240)
#define UI_W 320
#define UI_H 240

// Paleta RGB565 (misma paleta que la version ESP32-P4)
#define C_BG            0x0841
#define C_PANEL         0x18E3
#define C_BORDER        0x39E7
#define C_WHITE         0xFFFF
#define C_GRAY          0xBDF7
#define C_CYAN          0x07FF
#define C_GREEN         0x07E0
#define C_RED           0xF800
#define C_AMBER         0xFD20
#define C_BTN           0x2124
#define C_BTN_ON        0x041F
#define C_ROSE_IN       0x2104
#define C_BADGE_OK_BG   0x0340
#define C_BADGE_KO_BG   0x5000
#define C_FLASH_BG      0x03E0

#define C565(h) lv_color_make((uint8_t)((((h) >> 11) & 0x1F) * 255 / 31), \
                              (uint8_t)((((h) >> 5) & 0x3F) * 255 / 63), \
                              (uint8_t)(((h) & 0x1F) * 255 / 31))

#define SEL_MAIN_PRESSED ((lv_style_selector_t)((uint32_t)LV_PART_MAIN | (uint32_t)LV_STATE_PRESSED))

typedef enum {
    PAGE_HUD = 0,
    PAGE_MENU,
    PAGE_DIAG,
    PAGE_WIFI,
    PAGE_CFG,
    PAGE_WIFI_SCAN,
    PAGE_WIFI_PASS,
    PAGE_COUNT
} ui_page_t;

extern ui_page_t ui_current_page;
extern lv_obj_t *ui_screens[PAGE_COUNT];

void ui_goto_page(ui_page_t page);
void ui_set_banner(const char *msg);
bool ui_banner_active(void);
const char *ui_banner_msg(void);
uint32_t ui_get_battery_mv(void);

void ui_flash_button(lv_obj_t *btn, lv_color_t accent, bool confirm);
void ui_button_set_accent(lv_obj_t *btn, lv_color_t accent);
bool ui_button_is_flashing(const lv_obj_t *btn);

lv_obj_t *ui_make_button(lv_obj_t *parent, const char *text, int x, int y,
                         int w, int h, lv_color_t accent,
                         lv_event_cb_t cb, void *user_data);
lv_obj_t *ui_button_label(const lv_obj_t *btn);
void ui_style_screen(lv_obj_t *scr);

lv_obj_t *ui_make_card(lv_obj_t *parent, const char *title, int x, int y,
                       int w, int h);
lv_obj_t *ui_card_value(const lv_obj_t *card);

lv_obj_t *ui_make_badge(lv_obj_t *parent, const char *text, int x, int y,
                        int w, int h, bool ok);
void ui_badge_set(lv_obj_t *badge, const char *text, bool ok);

void ui_set_flip180(bool flip);
bool ui_get_flip180(void);

void ui_build_menu_page(void);
void ui_update_menu_page(void);
void ui_build_diag_page(void);
void ui_update_diag_page(void);
void ui_build_wifi_page(void);
void ui_update_wifi_page(void);
void ui_build_cfg_page(void);
void ui_update_cfg_page(void);
void ui_build_scan_page(void);
void ui_update_scan_page(void);
void ui_build_pass_page(void);
void ui_update_pass_page(void);
