// Nucleo de la UI LVGL 9.6.1 + pagina HUD para LilyGO T-HMI (320x240).
#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <lvgl.h>

#include "ui_lvgl.h"
#include "ui_internal.h"
#include "display_thmi.h"
#include "wifi_manager.h"
#include "audio_ui.h"

extern "C" {
#include "platform.h"
#include "tracker/defines.h"
#include "config/runtime_config.h"

extern positionVector_t targetPosition;
extern float tiltTarget;
extern uint16_t pwmPan;
extern uint16_t pwmTilt;
extern bool gotFix;
extern bool lostTelemetry;
extern bool homeSet;
extern uint8_t telemetry_frequency;
extern int getHeading(void);
bool hud_has_mag(void);
}

#define WIFI_RSSI_GOOD_DBM (-75)

static lv_display_t *uiDisp = nullptr;
static lv_indev_t *uiIndev = nullptr;
static bool uiFlip180 = false;
static uint32_t uiBatteryMv = 0;

static const int32_t UI_STRIP_H = 24; // franjas 320x24 = 15.360 B RAM interna
static uint8_t *uiLvBuf = nullptr;

ui_page_t ui_current_page = PAGE_HUD;
lv_obj_t *ui_screens[PAGE_COUNT] = {nullptr};

extern "C" void *u360_lv_mem_pool_alloc(size_t size)
{
    void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) {
        p = heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (!p) Serial.println("[ui] ERROR: pool LVGL sin memoria");
    return p;
}

void ui_set_battery_mv(uint32_t mv)
{
    uiBatteryMv = mv;
}

uint32_t ui_get_battery_mv(void)
{
    return uiBatteryMv;
}

// ---------------------------------------------------------------------------
// Flush y tactil (LovyanGFX gestiona la rotacion hardware 1 / 3)
// ---------------------------------------------------------------------------
static void ui_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    const int32_t w = lv_area_get_width(area);
    const int32_t h = lv_area_get_height(area);
    thmi_draw_bitmap(area->x1, area->y1, w, h, (const uint16_t *)px_map);
    lv_display_flush_ready(disp);
}

static void ui_touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    uint16_t x = 0, y = 0;
    if (thmi_get_touch(&x, &y)) {
        data->point.x = x;
        data->point.y = y;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

void ui_set_flip180(bool flip)
{
    uiFlip180 = flip;
    thmi_set_flip180(flip);
    if (ui_current_page < PAGE_COUNT && ui_screens[ui_current_page]) {
        lv_obj_invalidate(ui_screens[ui_current_page]);
    }
}

bool ui_get_flip180(void) { return uiFlip180; }

// ---------------------------------------------------------------------------
// Banner de estado
// ---------------------------------------------------------------------------
static char statusBanner[40] = "READY";
static uint32_t bannerUntilMs = 0;

void ui_set_banner(const char *msg)
{
    snprintf(statusBanner, sizeof(statusBanner), "%s", msg);
    bannerUntilMs = millis() + 3000;
}

bool ui_banner_active(void) { return (int32_t)(millis() - bannerUntilMs) < 0; }
const char *ui_banner_msg(void) { return statusBanner; }

// ---------------------------------------------------------------------------
// Navegacion
// ---------------------------------------------------------------------------
void ui_goto_page(ui_page_t page)
{
    if (page >= PAGE_COUNT || !ui_screens[page]) return;
    esp32_virtual_home_btn = 0;
    ui_current_page = page;
    lv_screen_load(ui_screens[page]);
}

// ---------------------------------------------------------------------------
// Estilo de botones y feedback verde
// ---------------------------------------------------------------------------
static void btn_apply_style(lv_obj_t *btn, lv_color_t accent, bool green, bool redBorder)
{
    const lv_color_t bgNormal    = green ? C565(C_FLASH_BG) : C565(C_BTN);
    const lv_color_t bgPressed   = green ? C565(C_FLASH_BG) : C565(C_BTN_ON);
    const lv_color_t borderNorm  = green ? C565(C_GREEN) : (redBorder ? C565(C_RED) : accent);
    const lv_color_t borderPress = green ? C565(C_GREEN) : (redBorder ? C565(C_RED) : C565(C_CYAN));
    lv_obj_set_style_bg_color(btn, bgNormal, LV_PART_MAIN);
    lv_obj_set_style_bg_color(btn, bgPressed, SEL_MAIN_PRESSED);
    lv_obj_set_style_border_color(btn, borderNorm, LV_PART_MAIN);
    lv_obj_set_style_border_color(btn, borderPress, SEL_MAIN_PRESSED);
}

static lv_obj_t *flashBtn = nullptr;
static lv_color_t flashAccent = {0};
static lv_timer_t *flashTimer = nullptr;

static void flash_restore_cb(lv_timer_t *t)
{
    (void)t;
    if (flashBtn) btn_apply_style(flashBtn, flashAccent, false, false);
    flashBtn = nullptr;
    flashTimer = nullptr;
}

void ui_flash_button(lv_obj_t *btn, lv_color_t accent, bool confirm)
{
    if (flashTimer) { lv_timer_del(flashTimer); flashTimer = nullptr; }
    if (flashBtn && flashBtn != btn) btn_apply_style(flashBtn, flashAccent, false, false);
    flashBtn = btn;
    flashAccent = accent;
    btn_apply_style(btn, accent, true, false);
    if (confirm) audio_play_confirm();
    else audio_play_tap();
    flashTimer = lv_timer_create(flash_restore_cb, 2000, nullptr);
    lv_timer_set_repeat_count(flashTimer, 1);
}

bool ui_button_is_flashing(const lv_obj_t *btn)
{
    return flashBtn == btn;
}

void ui_button_set_accent(lv_obj_t *btn, lv_color_t accent)
{
    if (flashBtn == btn) return;
    btn_apply_style(btn, accent, false, false);
}

// ---------------------------------------------------------------------------
// Factorias de widgets (320x240)
// ---------------------------------------------------------------------------
void ui_style_screen(lv_obj_t *scr)
{
    lv_obj_set_size(scr, UI_W, UI_H);
    lv_obj_set_style_bg_color(scr, C565(C_BG), LV_PART_MAIN);
    lv_obj_set_style_border_width(scr, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(scr, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(scr, 0, LV_PART_MAIN);
    lv_obj_set_style_text_color(scr, C565(C_WHITE), LV_PART_MAIN);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
}

lv_obj_t *ui_make_button(lv_obj_t *parent, const char *text, int x, int y,
                         int w, int h, lv_color_t accent,
                         lv_event_cb_t cb, void *user_data)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, w, h);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_style_radius(b, 6, LV_PART_MAIN);
    lv_obj_set_style_border_width(b, 1, LV_PART_MAIN);
    lv_obj_set_style_pad_all(b, 0, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(b, 0, LV_PART_MAIN);
    btn_apply_style(b, accent, false, false);

    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_color(l, C565(C_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_center(l);

    if (cb) lv_obj_add_event_cb(b, cb, LV_EVENT_PRESSED, user_data);
    return b;
}

lv_obj_t *ui_button_label(const lv_obj_t *btn)
{
    return lv_obj_get_child((lv_obj_t *)btn, 0);
}

lv_obj_t *ui_make_card(lv_obj_t *parent, const char *title, int x, int y,
                       int w, int h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_size(card, w, h);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_style_bg_color(card, C565(C_PANEL), LV_PART_MAIN);
    lv_obj_set_style_border_color(card, C565(C_BORDER), LV_PART_MAIN);
    lv_obj_set_style_border_width(card, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(card, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(card, 0, LV_PART_MAIN);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *t = lv_label_create(card);
    lv_label_set_text(t, title);
    lv_obj_set_style_text_color(t, C565(C_GRAY), LV_PART_MAIN);
    lv_obj_set_style_text_font(t, &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_pos(t, 5, 3);

    lv_obj_t *v = lv_label_create(card);
    lv_label_set_text(v, "---");
    lv_obj_set_style_text_color(v, C565(C_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(v, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(v, 5, 20);

    return card;
}

lv_obj_t *ui_card_value(const lv_obj_t *card)
{
    return lv_obj_get_child((lv_obj_t *)card, 1);
}

lv_obj_t *ui_make_badge(lv_obj_t *parent, const char *text, int x, int y,
                        int w, int h, bool ok)
{
    lv_obj_t *b = lv_obj_create(parent);
    lv_obj_set_size(b, w, h);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_style_radius(b, 4, LV_PART_MAIN);
    lv_obj_set_style_border_width(b, 1, LV_PART_MAIN);
    lv_obj_set_style_pad_all(b, 0, LV_PART_MAIN);
    lv_obj_remove_flag(b, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *l = lv_label_create(b);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_center(l);

    ui_badge_set(b, text, ok);
    return b;
}

void ui_badge_set(lv_obj_t *badge, const char *text, bool ok)
{
    lv_obj_t *l = lv_obj_get_child(badge, 0);
    if (strcmp(lv_label_get_text(l), text) != 0) {
        lv_label_set_text(l, text);
    }
    lv_color_t bg = ok ? C565(C_BADGE_OK_BG) : C565(C_BADGE_KO_BG);
    lv_color_t bd = ok ? C565(C_GREEN) : C565(C_RED);
    lv_obj_set_style_bg_color(badge, bg, LV_PART_MAIN);
    lv_obj_set_style_border_color(badge, bd, LV_PART_MAIN);
    lv_obj_set_style_text_color(l, C565(C_WHITE), LV_PART_MAIN);
}

// ---------------------------------------------------------------------------
// Canvas: rosa de los vientos (120x120) + icono Wi-Fi (24x24)
// ---------------------------------------------------------------------------
#define ROSE_SIZE 120
#define ROSE_C    60
#define ROSE_R    55
static uint16_t *roseBuf = nullptr;
static lv_obj_t *roseCanvas = nullptr;

#define WIFI_ICON_SIZE 24
#define WIFI_ICON_C    12
static uint16_t *wifiIconBuf = nullptr;
static lv_obj_t *wifiIconCanvas = nullptr;

static inline void rose_px(int x, int y, uint16_t c)
{
    if ((uint32_t)x < ROSE_SIZE && (uint32_t)y < ROSE_SIZE) {
        roseBuf[y * ROSE_SIZE + x] = c;
    }
}

static void rose_fill_rect(int x, int y, int w, int h, uint16_t c)
{
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++)
            rose_px(x + i, y + j, c);
}

static void rose_line(int x0, int y0, int x1, int y1, uint16_t c, int thick)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int half = thick / 2;
    while (1) {
        rose_fill_rect(x0 - half, y0 - half, thick, thick, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void rose_circle(int cx, int cy, int r, uint16_t c)
{
    int x = r, y = 0, err = 1 - x;
    while (x >= y) {
        rose_px(cx + x, cy + y, c); rose_px(cx + y, cy + x, c);
        rose_px(cx - y, cy + x, c); rose_px(cx - x, cy + y, c);
        rose_px(cx - x, cy - y, c); rose_px(cx - y, cy - x, c);
        rose_px(cx + y, cy - x, c); rose_px(cx + x, cy - y, c);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x + 1); }
    }
}

static void rose_redraw(int hdg10, bool magValid, float brgDeg)
{
    if (!roseBuf) return;
    for (int i = 0; i < ROSE_SIZE * ROSE_SIZE; i++) roseBuf[i] = C_BG;

    rose_circle(ROSE_C, ROSE_C, ROSE_R, C_BORDER);
    rose_circle(ROSE_C, ROSE_C, ROSE_R - 1, C_BORDER);
    rose_circle(ROSE_C, ROSE_C, ROSE_R - 20, C_ROSE_IN);

    for (int deg = 0; deg < 360; deg += 30) {
        float rad = deg * 3.1415926f / 180.0f;
        int len = (deg % 90 == 0) ? 7 : 4;
        int x1 = ROSE_C + (int)roundf(sinf(rad) * (ROSE_R - 1));
        int y1 = ROSE_C - (int)roundf(cosf(rad) * (ROSE_R - 1));
        int x2 = ROSE_C + (int)roundf(sinf(rad) * (ROSE_R - 1 - len));
        int y2 = ROSE_C - (int)roundf(cosf(rad) * (ROSE_R - 1 - len));
        rose_line(x1, y1, x2, y2, (deg == 0) ? C_RED : C_GRAY, 1);
    }

    // Bearing objetivo (ambar)
    {
        float rad = brgDeg * 3.1415926f / 180.0f;
        int tx = ROSE_C + (int)roundf(sinf(rad) * (ROSE_R - 10));
        int ty = ROSE_C - (int)roundf(cosf(rad) * (ROSE_R - 10));
        rose_line(ROSE_C, ROSE_C, tx, ty, C_AMBER, 2);
        rose_fill_rect(tx - 2, ty - 2, 5, 5, C_AMBER);
    }

    // Rumbo del tracker (cian)
    if (magValid) {
        float rad = (hdg10 * 0.1f) * 3.1415926f / 180.0f;
        int hx = ROSE_C + (int)roundf(sinf(rad) * (ROSE_R - 14));
        int hy = ROSE_C - (int)roundf(cosf(rad) * (ROSE_R - 14));
        rose_line(ROSE_C, ROSE_C, hx, hy, C_CYAN, 2);
        rose_fill_rect(hx - 2, hy - 2, 5, 5, C_CYAN);
    }

    rose_fill_rect(ROSE_C - 3, ROSE_C - 3, 6, 6, C_WHITE);
}

static void wifi_icon_redraw(bool connected, int rssi)
{
    if (!wifiIconBuf) return;
    uint16_t activeCol = !connected ? C_RED
                       : (rssi >= WIFI_RSSI_GOOD_DBM ? C_GREEN : C_AMBER);
    int bars = !connected ? 3 : (rssi >= WIFI_RSSI_GOOD_DBM ? 3 : 2);
    const int cx = WIFI_ICON_C, cy = 19;

    for (int i = 0; i < WIFI_ICON_SIZE * WIFI_ICON_SIZE; i++) wifiIconBuf[i] = C_BG;

    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
            wifiIconBuf[(cy + dy) * WIFI_ICON_SIZE + (cx + dx)] = activeCol;

    const int radii[3] = {5, 9, 13};
    for (int b = 0; b < 3; b++) {
        uint16_t col = (b < bars) ? activeCol : C_BORDER;
        int r = radii[b];
        for (int a = -48; a <= 48; a += 6) {
            float rad = a * 3.1415926f / 180.0f;
            int px = cx + (int)roundf(sinf(rad) * r);
            int py = cy - (int)roundf(cosf(rad) * r);
            if ((uint32_t)px < WIFI_ICON_SIZE && (uint32_t)py < WIFI_ICON_SIZE) {
                wifiIconBuf[py * WIFI_ICON_SIZE + px] = col;
            }
        }
    }
    if (!connected) {
        for (int t = 0; t <= 16; t++) {
            int x = 4 + t;
            int y = 19 - t;
            if ((uint32_t)x < WIFI_ICON_SIZE && (uint32_t)y < WIFI_ICON_SIZE) {
                wifiIconBuf[y * WIFI_ICON_SIZE + x] = C_RED;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Pagina HUD (320x240)
// ---------------------------------------------------------------------------
static lv_obj_t *hud_badgeTlm = nullptr;
static lv_obj_t *hud_badgeGps = nullptr;
static lv_obj_t *hud_badgeHome = nullptr;
static lv_obj_t *hud_hzLabel = nullptr;
static lv_obj_t *hud_batLabel = nullptr;
static lv_obj_t *hud_cardHdg = nullptr;
static lv_obj_t *hud_cardBrg = nullptr;
static lv_obj_t *hud_cardTilt = nullptr;
static lv_obj_t *hud_cardDist = nullptr;
static lv_obj_t *hud_cardAlt = nullptr;
static lv_obj_t *hud_cardPwm = nullptr;
static lv_obj_t *hud_btnHome = nullptr;
static lv_obj_t *hud_btnMenu = nullptr;

#define HOME_RESET_HOLD_MS 2000
static lv_timer_t *homeHoldTimer = nullptr;

static void home_hold_cb(lv_timer_t *t)
{
    (void)t;
    homeHoldTimer = nullptr; // repeat_count == 1: LVGL lo destruye al volver
    if (flashBtn == hud_btnHome) {
        if (flashTimer) { lv_timer_del(flashTimer); flashTimer = nullptr; }
        flashBtn = nullptr;
    }
    lv_label_set_text(ui_button_label(hud_btnHome), "RESET!");
    btn_apply_style(hud_btnHome, C565(C_BORDER), false, true);
}

static void home_pressed_cb(lv_event_t *e)
{
    (void)e;
    esp32_virtual_home_btn = 1;
    ui_flash_button(hud_btnHome, C565(C_BORDER), true);
    if (homeHoldTimer) lv_timer_del(homeHoldTimer);
    homeHoldTimer = lv_timer_create(home_hold_cb, HOME_RESET_HOLD_MS, nullptr);
    lv_timer_set_repeat_count(homeHoldTimer, 1);
}

static void home_released_cb(lv_event_t *e)
{
    (void)e;
    esp32_virtual_home_btn = 0;
    if (homeHoldTimer) { lv_timer_del(homeHoldTimer); homeHoldTimer = nullptr; }
    lv_label_set_text(ui_button_label(hud_btnHome), "SET HOME");
    btn_apply_style(hud_btnHome, C565(C_BORDER), false, false);
}

static void menu_pressed_cb(lv_event_t *e)
{
    (void)e;
    ui_flash_button(hud_btnMenu, C565(C_BORDER), true);
    ui_goto_page(PAGE_MENU);
}

static void build_hud_page(void)
{
    lv_obj_t *scr = lv_obj_create(nullptr);
    ui_style_screen(scr);
    ui_screens[PAGE_HUD] = scr;

    // Barra superior (y=0..22)
    hud_badgeTlm  = ui_make_badge(scr, "NO TLM",  2, 2, 50, 18, false);
    hud_badgeGps  = ui_make_badge(scr, "NO FIX", 54, 2, 50, 18, false);
    hud_badgeHome = ui_make_badge(scr, "NO HOM", 106, 2, 54, 18, false);

    wifiIconBuf = (uint16_t *)heap_caps_malloc(WIFI_ICON_SIZE * WIFI_ICON_SIZE * sizeof(uint16_t),
                                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (wifiIconBuf) {
        wifiIconCanvas = lv_canvas_create(scr);
        lv_canvas_set_buffer(wifiIconCanvas, wifiIconBuf, WIFI_ICON_SIZE, WIFI_ICON_SIZE,
                             LV_COLOR_FORMAT_RGB565);
        lv_obj_set_pos(wifiIconCanvas, 164, 0);
    }

    hud_hzLabel = lv_label_create(scr);
    lv_label_set_text(hud_hzLabel, " 0Hz");
    lv_obj_set_style_text_font(hud_hzLabel, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_pos(hud_hzLabel, 192, 4);

    hud_batLabel = lv_label_create(scr);
    lv_label_set_text(hud_batLabel, " 0.0V");
    lv_obj_set_style_text_font(hud_batLabel, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(hud_batLabel, C565(C_GREEN), LV_PART_MAIN);
    lv_obj_set_pos(hud_batLabel, 260, 4);

    // Rosa de los vientos (izquierda, 120x120 en x=10, y=58)
    roseBuf = (uint16_t *)heap_caps_malloc(ROSE_SIZE * ROSE_SIZE * sizeof(uint16_t),
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (roseBuf) {
        roseCanvas = lv_canvas_create(scr);
        lv_canvas_set_buffer(roseCanvas, roseBuf, ROSE_SIZE, ROSE_SIZE, LV_COLOR_FORMAT_RGB565);
        lv_obj_set_pos(roseCanvas, 10, 58);
    }

    const struct { const char *t; int x, y; } dirs[] = {
        {"N", 66, 44}, {"E", 131, 112}, {"S", 66, 180}, {"W", 1, 112}
    };
    for (int i = 0; i < 4; i++) {
        lv_obj_t *l = lv_label_create(scr);
        lv_label_set_text(l, dirs[i].t);
        lv_obj_set_style_text_color(l, C565(C_GRAY), LV_PART_MAIN);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_10, LV_PART_MAIN);
        lv_obj_set_pos(l, dirs[i].x, dirs[i].y);
    }

    // 6 cards de telemetria (derecha, 2x3)
    hud_cardHdg  = ui_make_card(scr, "HDG",  142,  26, 85, 46);
    hud_cardBrg  = ui_make_card(scr, "BRG",  231,  26, 85, 46);
    hud_cardTilt = ui_make_card(scr, "TILT", 142,  76, 85, 46);
    hud_cardDist = ui_make_card(scr, "DIST", 231,  76, 85, 46);
    hud_cardAlt  = ui_make_card(scr, "ALT",  142, 126, 85, 46);
    hud_cardPwm  = ui_make_card(scr, "PWM",  231, 126, 85, 46);

    lv_obj_set_style_text_color(ui_card_value(hud_cardHdg), C565(C_CYAN), LV_PART_MAIN);
    lv_obj_set_style_text_color(ui_card_value(hud_cardBrg), C565(C_AMBER), LV_PART_MAIN);
    lv_obj_set_style_text_color(ui_card_value(hud_cardTilt), C565(C_GREEN), LV_PART_MAIN);
    lv_obj_set_style_text_color(ui_card_value(hud_cardPwm), C565(C_GRAY), LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_card_value(hud_cardPwm), &lv_font_montserrat_12, LV_PART_MAIN);

    // Botones de accion (abajo derecha)
    hud_btnHome = ui_make_button(scr, "SET HOME", 142, 180, 85, 54,
                                 C565(C_BORDER), home_pressed_cb, nullptr);
    lv_obj_add_event_cb(hud_btnHome, home_released_cb, LV_EVENT_PRESS_LOST, nullptr);
    lv_obj_add_event_cb(hud_btnHome, home_released_cb, LV_EVENT_RELEASED, nullptr);

    hud_btnMenu = ui_make_button(scr, "MENU/CAL", 231, 180, 85, 54,
                                 C565(C_BORDER), menu_pressed_cb, nullptr);
}

static int hdg_delta(int a, int b)
{
    int d = abs(a - b);
    if (d > 1800) d = 3600 - d;
    return d;
}

static int lastHdg10 = -1;
static int lastBrg10 = -1;
static bool lastWifiConn = false;
static int lastWifiRssi = -999;

static void hud_set_text_if_changed(lv_obj_t *lbl, const char *txt)
{
    if (strcmp(lv_label_get_text(lbl), txt) != 0) {
        lv_label_set_text(lbl, txt);
    }
}

static void hud_update_cb(lv_timer_t *t)
{
    (void)t;
    if (ui_current_page != PAGE_HUD) return;

    ui_badge_set(hud_badgeTlm,  lostTelemetry ? "NO TLM" : "TLM OK", !lostTelemetry);
    ui_badge_set(hud_badgeGps,  gotFix        ? "GPS OK" : "NO FIX",  gotFix);
    ui_badge_set(hud_badgeHome, homeSet       ? "HOME"   : "NO HOM",  homeSet);

    char buf[24];
    snprintf(buf, sizeof(buf), "%2uHz", (unsigned)telemetry_frequency);
    hud_set_text_if_changed(hud_hzLabel, buf);
    lv_color_t hzCol = (telemetry_frequency >= 10) ? C565(C_GREEN)
                     : (telemetry_frequency > 0 ? C565(C_AMBER) : C565(C_RED));
    lv_obj_set_style_text_color(hud_hzLabel, hzCol, LV_PART_MAIN);

    float batV = uiBatteryMv * 0.001f;
    snprintf(buf, sizeof(buf), "%4.1fV", (double)batV);
    hud_set_text_if_changed(hud_batLabel, buf);
    lv_color_t batCol = (uiBatteryMv >= 3700) ? C565(C_GREEN)
                      : (uiBatteryMv >= 3400 ? C565(C_AMBER) : C565(C_RED));
    lv_obj_set_style_text_color(hud_batLabel, batCol, LV_PART_MAIN);

    bool conn = wifi_mgr_is_connected();
    int rssi = wifi_mgr_get_rssi();
    if (wifiIconCanvas && (conn != lastWifiConn || rssi != lastWifiRssi)) {
        lastWifiConn = conn;
        lastWifiRssi = rssi;
        wifi_icon_redraw(conn, rssi);
        lv_obj_invalidate(wifiIconCanvas);
    }

    int hdg10 = getHeading();
    bool magValid = hud_has_mag() && hdg10 >= 0 && hdg10 < 3600;
    int brg10 = (int)(targetPosition.heading % 3600);

    if (magValid) snprintf(buf, sizeof(buf), "%3d DEG", hdg10 / 10);
    else snprintf(buf, sizeof(buf), "NO MAG");
    hud_set_text_if_changed(ui_card_value(hud_cardHdg), buf);
    lv_obj_set_style_text_color(ui_card_value(hud_cardHdg),
                                magValid ? C565(C_CYAN) : C565(C_RED), LV_PART_MAIN);

    snprintf(buf, sizeof(buf), "%3u DEG", (unsigned)(brg10 / 10));
    hud_set_text_if_changed(ui_card_value(hud_cardBrg), buf);

    snprintf(buf, sizeof(buf), "%2d DEG", (int)tiltTarget);
    hud_set_text_if_changed(ui_card_value(hud_cardTilt), buf);

    snprintf(buf, sizeof(buf), "%lu M", (unsigned long)targetPosition.distance);
    hud_set_text_if_changed(ui_card_value(hud_cardDist), buf);

    snprintf(buf, sizeof(buf), "%d M", (int)targetPosition.alt);
    hud_set_text_if_changed(ui_card_value(hud_cardAlt), buf);

    snprintf(buf, sizeof(buf), "%u/%u", (unsigned)pwmPan, (unsigned)pwmTilt);
    hud_set_text_if_changed(ui_card_value(hud_cardPwm), buf);

    if (!roseBuf || !roseCanvas) return;
    if (hdg_delta(hdg10, lastHdg10) >= 2 || hdg_delta(brg10, lastBrg10) >= 2 ||
        lastHdg10 < 0) {
        lastHdg10 = hdg10;
        lastBrg10 = brg10;
        rose_redraw(hdg10, magValid, brg10 * 0.1f);
        lv_obj_invalidate(roseCanvas);
    }
}

// ---------------------------------------------------------------------------
// Init / loop
// ---------------------------------------------------------------------------
void ui_lvgl_init(void)
{
    lv_init();
    lv_tick_set_cb([]() -> uint32_t { return (uint32_t)millis(); });

    const uint32_t bufSize = (uint32_t)(UI_W * UI_STRIP_H * 2);
    uiLvBuf = (uint8_t *)heap_caps_malloc(bufSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!uiLvBuf) uiLvBuf = (uint8_t *)ps_malloc(bufSize);
    if (!uiLvBuf) {
        Serial.println("[ui] ERROR: sin buffer de render LVGL");
        return;
    }

    uiDisp = lv_display_create(UI_W, UI_H);
    lv_display_set_buffers(uiDisp, uiLvBuf, nullptr, bufSize, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(uiDisp, ui_flush_cb);

    uiIndev = lv_indev_create();
    lv_indev_set_type(uiIndev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(uiIndev, ui_touch_read_cb);

    build_hud_page();
    ui_build_menu_page();
    ui_build_diag_page();
    ui_build_wifi_page();
    ui_build_cfg_page();
    ui_build_scan_page();
    ui_build_pass_page();

    ui_goto_page(PAGE_HUD);

    lv_timer_create(hud_update_cb, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_menu_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_cfg_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_diag_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_wifi_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_scan_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_pass_page(); }, 250, nullptr);

    Serial.printf("[ui] UI LVGL T-HMI init OK: %dx%d, buffer %lu B, partial\n",
                  UI_W, UI_H, (unsigned long)bufSize);
}

void ui_lvgl_loop(void)
{
    lv_timer_handler();
}
