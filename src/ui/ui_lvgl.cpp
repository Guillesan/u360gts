// Nucleo de la UI LVGL + pagina principal (HUD) del tracker.
//
// Port de hud.cpp al stack LVGL 9.6.1 (rama feat/ui-lvgl):
// - Display: lv_display_create(480,800) + lv_display_set_rotation(90) ->
//   lienzo logico landscape 800x480 (los getters de LVGL invierten hor/ver
//   con rotacion 90/270; los campos crudos siguen siendo los fisicos).
// - Render PARTIAL: LVGL parte el area invalidada en franjas del buffer
//   (800x24 filas logicas) y las entrega al flush_cb EN ORIENTACION LOGICA (la
//   rotacion por matriz de LVGL solo existe en modos DIRECT/FULL, no en
//   PARTIAL: lv_display_set_matrix_rotation lo rechaza).
// - flush_cb: rota cada franja logica->fisica con la misma transformacion que
//   blit_rotated() de hud.cpp (CCW por defecto: px=479-ly, py=lx; CW con
//   flip 180: px=ly, py=799-lx) y blita con lcd_draw_bitmap.
// - Tactil: coords crudas del GT911 (portrait 480x800); LVGL las rota solo
//   (indev_pointer_proc -> lv_display_rotate_point[_ccw]). Con
//   lv_indev_set_ccw el mapeo resulta lx=ry, ly=479-rx = el CCW por
//   defecto de hud.cpp; con clear_ccw, lx=799-ry, ly=rx = el CW (flip).
//
// Actualizacion: timers LVGL por pagina (250 ms, mismo ritmo de throttle que
// hud_update) que solo tocan los widgets dinamicos; LVGL redibuja solo las
// areas sucias (nada del full-redraw + full-blit del HUD artesanal).

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <lvgl.h>

#include "ui_lvgl.h"
#include "ui_internal.h"
#include "pins_config.h"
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

// Umbral RSSI del icono Wi-Fi (mismo que hud.cpp).
#define WIFI_RSSI_GOOD_DBM (-75)

// ---------------------------------------------------------------------------
// Estado del nucleo
// ---------------------------------------------------------------------------
static st7701_lcd *uiLcd = nullptr;
static gt911_touch *uiTouch = nullptr;
static lv_display_t *uiDisp = nullptr;
static lv_indev_t *uiIndev = nullptr;

static bool uiFlip180 = false; // false: 90 CCW (default), true: 90 CW

// Buffer de render LVGL (internal RAM: velocidad de render) y buffer
// temporal de franja rotada (PSRAM: el blit DMA del DSI ya lee de PSRAM en
// el HUD artesanal sin problemas).
static const int32_t UI_STRIP_H = 24; // franjas logicas de 800x24 = 38.400 B
static uint8_t *uiLvBuf = nullptr;
static uint8_t *uiRotBuf = nullptr;

ui_page_t ui_current_page = PAGE_HUD;
lv_obj_t *ui_screens[PAGE_COUNT] = {nullptr};

// Alocador del pool de LVGL (LV_MEM_POOL_ALLOC en lv_conf.h): PSRAM con
// fallback a interna. El pool builtin default (64 KB en .bss interna) se
// queda corto con las paginas SCAN/PASS del port (~120 objetos; el teclado
// QWERTY solo ~76): el lv_malloc de las mascaras de radio del renderer SW
// devolvia NULL y el primer fill redondeado crasheaba (Guru ~0,4 s despues
// de Ready). PSRAM tiene varios MB y ademas libera los 64 KB de .bss
// interna para el heap del sistema (WiFi/tareas). Lo llama lv_mem_init()
// (desde lv_init): la PSRAM ya esta inicializada ahi (initArduino).
extern "C" void *u360_lv_mem_pool_alloc(size_t size)
{
    void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) {
        Serial.printf("[ui] AVISO: pool LVGL sin PSRAM (%lu B), probando interna\n",
                      (unsigned long)size);
        p = heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (!p) Serial.println("[ui] ERROR: pool LVGL sin memoria");
    return p;
}

// ---------------------------------------------------------------------------
// flush: rota la franja logica a fisica y blita al panel
// ---------------------------------------------------------------------------
static void ui_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    const int32_t w = lv_area_get_width(area);  // ancho logico
    const int32_t h = lv_area_get_height(area); // alto logico (<= UI_STRIP_H)
    // Ojo: lv_draw_buf_width_to_stride devuelve BYTES; el buffer se indexa
    // en uint16_t, así que el stride en píxeles es bytes/2 (RGB565).
    const uint32_t srcStride = lv_draw_buf_width_to_stride(w, LV_COLOR_FORMAT_RGB565) / 2;
    const uint16_t *src = (const uint16_t *)px_map;
    uint16_t *dst = (uint16_t *)uiRotBuf;
    int32_t px1, py1, px2, py2;

    if (!uiFlip180) {
        // CCW (default hud.cpp): logical (lx,ly) -> physical (479-ly, lx).
        // Region fisica: x in [479-ly2, 479-ly1], y in [lx1, lx1+w-1].
        px1 = LCD_H_RES - 1 - area->y2;
        py1 = area->x1;
        px2 = LCD_H_RES - 1 - area->y1;
        py2 = area->x1 + w - 1;
        // dst fila i (=py-lx1), col h-1-j (=px-px1): dst[i*h + (h-1-j)] = src[j*stride + i]
        for (int32_t i = 0; i < w; i++) {
            uint16_t *row = dst + i * h;
            for (int32_t j = 0; j < h; j++) {
                row[h - 1 - j] = src[(uint32_t)j * srcStride + i];
            }
        }
    } else {
        // CW (hudFlip180): logical (lx,ly) -> physical (ly, 799-lx).
        px1 = area->y1;
        py1 = LCD_V_RES - (area->x1 + w);
        px2 = area->y2;
        py2 = LCD_V_RES - 1 - area->x1;
        // dst[(w-1-i)*h + j] = src[j*stride + i]
        for (int32_t i = 0; i < w; i++) {
            uint16_t *row = dst + (w - 1 - i) * h;
            for (int32_t j = 0; j < h; j++) {
                row[j] = src[(uint32_t)j * srcStride + i];
            }
        }
    }

    uiLcd->lcd_draw_bitmap((uint16_t)px1, (uint16_t)py1,
                           (uint16_t)(px2 + 1), (uint16_t)(py2 + 1), dst);
    lv_display_flush_ready(disp);
}

// ---------------------------------------------------------------------------
// tactil: GT911 crudo; LVGL aplica la rotacion del display solo
// ---------------------------------------------------------------------------
static void ui_touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    uint16_t x = 0, y = 0;
    if (uiTouch && uiTouch->getTouch(&x, &y)) {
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
    if (uiIndev) {
        if (flip) lv_indev_clear_ccw(uiIndev); // CW: lx=799-ry, ly=rx
        else lv_indev_set_ccw(uiIndev);        // CCW: lx=ry, ly=479-rx
    }
    // El panel fisico conserva los pixeles de la orientacion anterior: sin
    // invalidacion TOTAL, solo las areas que LVGL re-renderice (el boton del
    // flash, el banner...) se blitearian con la transformacion de franjas
    // nueva y el resto quedaria "fantasma" en la orientacion vieja, con
    // artefactos en las juntas. La screen activa entera se re-renderiza y
    // cada franja se rota/blita ya con el caso nuevo.
    if (ui_current_page < PAGE_COUNT && ui_screens[ui_current_page]) {
        lv_obj_invalidate(ui_screens[ui_current_page]);
    }
}

bool ui_get_flip180(void) { return uiFlip180; }

// ---------------------------------------------------------------------------
// Banner de estado (set_banner de hud.cpp)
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
    // Seguridad: si se navega con SET HOME oprimido (no deberia pasar con
    // un solo punto de tacto, pero el nucleo consume esp32_virtual_home_btn
    // cada ciclo), dejar el boton virtual a 0.
    esp32_virtual_home_btn = 0;
    ui_current_page = page;
    lv_screen_load(ui_screens[page]);
}

// ---------------------------------------------------------------------------
// Estilo de botones: replica exacta de draw_button() de hud.cpp
// (bg/border según greenActive / pressed / forceBorder).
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

// Feedback verde 2 s (trigger_flash de hud.cpp): un boton a la vez.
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
    if (flashBtn == btn) return; // el feedback verde manda hasta expirar
    btn_apply_style(btn, accent, false, false);
}

// ---------------------------------------------------------------------------
// Factorias de widgets (ui_internal.h)
// ---------------------------------------------------------------------------
void ui_style_screen(lv_obj_t *scr)
{
    lv_obj_set_size(scr, LCD_V_RES, LCD_H_RES); // logico 800x480
    lv_obj_set_style_bg_color(scr, C565(C_BG), LV_PART_MAIN);
    lv_obj_set_style_border_width(scr, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(scr, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(scr, 0, LV_PART_MAIN);
    lv_obj_set_style_text_color(scr, C565(C_WHITE), LV_PART_MAIN);
}

lv_obj_t *ui_make_button(lv_obj_t *parent, const char *text, int x, int y,
                         int w, int h, lv_color_t accent,
                         lv_event_cb_t cb, void *user_data)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_size(b, w, h);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_style_radius(b, 14, LV_PART_MAIN);
    lv_obj_set_style_border_width(b, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_all(b, 0, LV_PART_MAIN);
    btn_apply_style(b, accent, false, false);

    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_color(l, C565(C_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_center(l);

    // hud.cpp actua en "tap" (inicio del toque): LV_EVENT_PRESSED es el
    // equivalente exacto (dispara al oprimir, sin esperar release).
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
    lv_obj_set_style_border_width(card, 2, LV_PART_MAIN);
    lv_obj_set_style_radius(card, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(card, 0, LV_PART_MAIN);

    lv_obj_t *t = lv_label_create(card);
    lv_label_set_text(t, title);
    lv_obj_set_style_text_color(t, C565(C_GRAY), LV_PART_MAIN);
    lv_obj_set_style_text_font(t, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_pos(t, 12, 10);

    lv_obj_t *v = lv_label_create(card);
    lv_label_set_text(v, "--");
    lv_obj_set_style_text_color(v, C565(C_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(v, &lv_font_montserrat_28, LV_PART_MAIN);
    lv_obj_set_pos(v, 12, 44);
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
    lv_obj_set_style_bg_color(b, ok ? C565(C_BADGE_OK_BG) : C565(C_BADGE_KO_BG), LV_PART_MAIN);
    lv_obj_set_style_border_color(b, ok ? C565(C_GREEN) : C565(C_RED), LV_PART_MAIN);
    lv_obj_set_style_border_width(b, 2, LV_PART_MAIN);
    lv_obj_set_style_radius(b, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(b, 0, LV_PART_MAIN);

    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_color(l, C565(C_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_center(l);
    return b;
}

void ui_badge_set(lv_obj_t *badge, const char *text, bool ok)
{
    lv_obj_set_style_bg_color(badge, ok ? C565(C_BADGE_OK_BG) : C565(C_BADGE_KO_BG), LV_PART_MAIN);
    lv_obj_set_style_border_color(badge, ok ? C565(C_GREEN) : C565(C_RED), LV_PART_MAIN);
    lv_label_set_text(ui_button_label(badge), text);
}

// ---------------------------------------------------------------------------
// Pagina HUD: rosa de los vientos (canvas) + icono wifi (canvas) + cards
// ---------------------------------------------------------------------------

// Canvas de la rosa: 300x300 (radio 148 + margenes), centro en (150,150).
// El buffer vive en PSRAM; se redrawea solo cuando rumbo/rumbo-cambio
// cambian >= 0.2 grados (el HUD artesanal redibujaba todo a 4 Hz fijo).
//
// OJO: los buffers de canvas se rellenan con pixeles RGB565 CRUDOS
// (uint16_t = valor hex 565 directo), NO con lv_color_t: en 9.6
// lv_color_t es un struct de 3 bytes (b,g,r) y lv_canvas lo interpreta
// como 16 bits (lv_color.h). C565() sigue siendo lo correcto para
// estilos (lv_obj_set_style_*_color), que si consumen lv_color_t.
#define ROSE_SIZE 300
#define ROSE_C    150
static uint16_t *roseBuf = nullptr;
static lv_obj_t *roseCanvas = nullptr;
static lv_obj_t *wifiIconCanvas = nullptr;
static uint16_t *wifiIconBuf = nullptr;
#define WIFI_ICON_SIZE 44
#define WIFI_ICON_C    22

static inline void rose_px(int x, int y, uint16_t c)
{
    if ((uint32_t)x < ROSE_SIZE && (uint32_t)y < ROSE_SIZE) {
        roseBuf[y * ROSE_SIZE + x] = c;
    }
}

// Primitivas portadas de hud.cpp (misma rasterización, mismo aspecto).
static void rose_fill_rect(int x, int y, int w, int h, uint16_t c)
{
    for (int row = y; row < y + h; row++) {
        for (int col = x; col < x + w; col++) {
            rose_px(col, row, c);
        }
    }
}

static void rose_draw_line(int x0, int y0, int x1, int y1, uint16_t c, int thickness)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    while (true) {
        rose_fill_rect(x0 - thickness / 2, y0 - thickness / 2, thickness, thickness, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

// Fase 19 de hud.cpp: pasos adaptativos (cuerda <= ~1 px) para que el arco
// no deje huecos en radios grandes.
static void rose_draw_circle(int cx, int cy, int r, uint16_t c)
{
    int n = (int)(r * 6.5f);
    if (n < 64) n = 64;
    for (int i = 0; i < n; i++) {
        float rad = i * (2.0f * 3.1415926f / n);
        int x = cx + (int)(sinf(rad) * r);
        int y = cy - (int)(cosf(rad) * r);
        rose_fill_rect(x - 1, y - 1, 2, 2, c);
    }
}

static void rose_redraw(int hdg10, bool magValid, float brgDeg)
{
    // Fondo = color de pantalla (el canvas se superpone al bg).
    for (int32_t i = 0; i < ROSE_SIZE * ROSE_SIZE; i++) roseBuf[i] = C_BG;

    rose_draw_circle(ROSE_C, ROSE_C, 148, C_BORDER);
    rose_draw_circle(ROSE_C, ROSE_C, 100, C_ROSE_IN);

    if (magValid) {
        float hdgRad = hdg10 * 0.1f * 3.1415926f / 180.0f;
        rose_draw_line(ROSE_C, ROSE_C,
                       ROSE_C + (int)(sinf(hdgRad) * 134),
                       ROSE_C - (int)(cosf(hdgRad) * 134),
                       C_CYAN, 4);
    }
    float brgRad = brgDeg * 3.1415926f / 180.0f;
    rose_draw_line(ROSE_C, ROSE_C,
                   ROSE_C + (int)(sinf(brgRad) * 140),
                   ROSE_C - (int)(cosf(brgRad) * 140),
                   C_AMBER, 4);
    rose_fill_rect(ROSE_C - 5, ROSE_C - 5, 10, 10, C_WHITE);
}

// Icono wifi (port de draw_wifi_icon de hud.cpp): punto central + 3 arcos
// + raya roja si no hay conexion.
static void wifi_icon_redraw(bool connected, int rssi)
{
    uint16_t activeCol = !connected ? C_RED
                       : (rssi >= WIFI_RSSI_GOOD_DBM ? C_GREEN : C_AMBER);
    int bars = !connected ? 3 : (rssi >= WIFI_RSSI_GOOD_DBM ? 3 : 2);
    const int cx = WIFI_ICON_C, cy = WIFI_ICON_C;

    for (int32_t i = 0; i < WIFI_ICON_SIZE * WIFI_ICON_SIZE; i++) {
        wifiIconBuf[i] = C_BG;
    }
    // punto central 5x5
    for (int dy2 = 0; dy2 < 5; dy2++) {
        for (int dx2 = 0; dx2 < 5; dx2++) {
            int px = cx - 2 + dx2, py = cy - 2 + dy2;
            if ((uint32_t)px < WIFI_ICON_SIZE && (uint32_t)py < WIFI_ICON_SIZE) {
                wifiIconBuf[py * WIFI_ICON_SIZE + px] = activeCol;
            }
        }
    }

    const int radii[3] = {7, 13, 19};
    for (int b = 0; b < 3; b++) {
        uint16_t col = (b < bars) ? activeCol : C_BORDER;
        int r = radii[b];
        for (int a = -48; a <= 48; a += 3) {
            float rad = a * 3.1415926f / 180.0f;
            int px = cx + (int)roundf(sinf(rad) * r);
            int py = cy - (int)roundf(cosf(rad) * r);
            // estampado 2x2 con clipping al canvas del icono
            for (int dy2 = 0; dy2 < 2; dy2++) {
                for (int dx2 = 0; dx2 < 2; dx2++) {
                    if ((uint32_t)(px - 1 + dx2) < WIFI_ICON_SIZE &&
                        (uint32_t)(py - 1 + dy2) < WIFI_ICON_SIZE) {
                        wifiIconBuf[(py - 1 + dy2) * WIFI_ICON_SIZE + (px - 1 + dx2)] = col;
                    }
                }
            }
        }
    }
    if (!connected) {
        // raya diagonal (cx-12,cy) -> (cx+12,cy-20), grosor 2
        for (int t = 0; t <= 24; t++) {
            int x = cx - 12 + t;
            int y = cy - (t * 20) / 24;
            for (int dy2 = 0; dy2 < 2; dy2++) {
                for (int dx2 = 0; dx2 < 2; dx2++) {
                    if ((uint32_t)(x + dx2) < WIFI_ICON_SIZE &&
                        (uint32_t)(y + dy2) < WIFI_ICON_SIZE) {
                        wifiIconBuf[(y + dy2) * WIFI_ICON_SIZE + (x + dx2)] = C_RED;
                    }
                }
            }
        }
    }
}

// Widgets de la pagina HUD (handles para el timer de update).
static lv_obj_t *hud_badgeTlm = nullptr;
static lv_obj_t *hud_badgeGps = nullptr;
static lv_obj_t *hud_badgeHome = nullptr;
static lv_obj_t *hud_hzLabel = nullptr;
static lv_obj_t *hud_cardHdg = nullptr;
static lv_obj_t *hud_cardBrg = nullptr;
static lv_obj_t *hud_cardTilt = nullptr;
static lv_obj_t *hud_cardDist = nullptr;
static lv_obj_t *hud_cardAlt = nullptr;
static lv_obj_t *hud_cardPwm = nullptr;
static lv_obj_t *hud_btnHome = nullptr;
static lv_obj_t *hud_btnMenu = nullptr;

// Long-press de SET HOME (mismo umbral que el nucleo: 2000 ms -> el core
// dispara RESET HOME al soltar; la UI avisa con "RESET HOME!" en rojo).
#define HOME_RESET_HOLD_MS 2000
static lv_timer_t *homeHoldTimer = nullptr;
static bool homeHoldActive = false;

static void home_hold_cb(lv_timer_t *t)
{
    (void)t;
    // repeat_count == 1: LVGL destruye este timer al volver de la callback.
    homeHoldTimer = nullptr;
    // Cancelar el flash verde de 2 s si seguía activo sobre SET HOME para que
    // flash_restore_cb no sobrescriba el borde rojo de RESET HOME!.
    if (flashBtn == hud_btnHome) {
        if (flashTimer) { lv_timer_del(flashTimer); flashTimer = nullptr; }
        flashBtn = nullptr;
    }
    // Umbral cruzado: feedback visual (equivalente a forceBorder del HUD).
    lv_label_set_text(ui_button_label(hud_btnHome), "RESET HOME!");
    btn_apply_style(hud_btnHome, C565(C_BORDER), false, true);
}

static void home_pressed_cb(lv_event_t *e)
{
    (void)e;
    esp32_virtual_home_btn = 1;
    ui_flash_button(hud_btnHome, C565(C_BORDER), true); // trigger_flash(1)
    homeHoldActive = true;
    if (homeHoldTimer) lv_timer_del(homeHoldTimer);
    homeHoldTimer = lv_timer_create(home_hold_cb, HOME_RESET_HOLD_MS, nullptr);
    lv_timer_set_repeat_count(homeHoldTimer, 1);
}

static void home_released_cb(lv_event_t *e)
{
    (void)e;
    esp32_virtual_home_btn = 0;
    homeHoldActive = false;
    if (homeHoldTimer) { lv_timer_del(homeHoldTimer); homeHoldTimer = nullptr; }
    lv_label_set_text(ui_button_label(hud_btnHome), "SET HOME");
    btn_apply_style(hud_btnHome, C565(C_BORDER), false, false);
}

static void menu_pressed_cb(lv_event_t *e)
{
    (void)e;
    ui_flash_button(hud_btnMenu, C565(C_BORDER), true); // trigger_flash(2)
    ui_goto_page(PAGE_MENU);
}

static void build_hud_page(void)
{
    lv_obj_t *scr = lv_obj_create(nullptr);
    ui_style_screen(scr);
    ui_screens[PAGE_HUD] = scr;

    // Barra superior
    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "U360GTS ESP32-P4");
    lv_obj_set_style_text_color(title, C565(C_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_pos(title, 16, 16);

    hud_badgeTlm = ui_make_badge(scr, "TLM OK", 236, 8, 122, 34, true);
    hud_badgeGps = ui_make_badge(scr, "GPS FIX", 366, 8, 122, 34, true);
    hud_badgeHome = ui_make_badge(scr, "HOME OK", 496, 8, 132, 34, true);

    // Icono wifi: canvas 44x44 centrado en (664,34)
    wifiIconBuf = (uint16_t *)heap_caps_malloc(WIFI_ICON_SIZE * WIFI_ICON_SIZE * sizeof(uint16_t),
                                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    wifiIconCanvas = lv_canvas_create(scr);
    lv_canvas_set_buffer(wifiIconCanvas, wifiIconBuf, WIFI_ICON_SIZE, WIFI_ICON_SIZE,
                         LV_COLOR_FORMAT_RGB565);
    lv_obj_align(wifiIconCanvas, LV_ALIGN_TOP_LEFT, 664 - WIFI_ICON_C, 34 - WIFI_ICON_C);

    hud_hzLabel = lv_label_create(scr);
    lv_label_set_text(hud_hzLabel, " 0 Hz");
    lv_obj_set_style_text_font(hud_hzLabel, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_set_pos(hud_hzLabel, 694, 14);

    // Rosa de los vientos: canvas 300x300 centrado en (178,262) + letras
    roseBuf = (uint16_t *)heap_caps_malloc(ROSE_SIZE * ROSE_SIZE * sizeof(uint16_t),
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    roseCanvas = lv_canvas_create(scr);
    lv_canvas_set_buffer(roseCanvas, roseBuf, ROSE_SIZE, ROSE_SIZE, LV_COLOR_FORMAT_RGB565);
    lv_obj_align(roseCanvas, LV_ALIGN_TOP_LEFT, 178 - ROSE_C, 262 - ROSE_C);

    const struct { const char *t; int x, y; } dirs[] = {
        {"N", 172, 94}, {"E", 334, 256}, {"S", 172, 418}, {"W", 10, 256}
    };
    for (int i = 0; i < 4; i++) {
        lv_obj_t *l = lv_label_create(scr);
        lv_label_set_text(l, dirs[i].t);
        lv_obj_set_style_text_color(l, C565(C_GRAY), LV_PART_MAIN);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_set_pos(l, dirs[i].x, dirs[i].y);
    }

    // Columna derecha: 6 cards de telemetria
    hud_cardHdg = ui_make_card(scr, "TRACKER HDG", 356, 56, 208, 92);
    hud_cardBrg = ui_make_card(scr, "TARGET BRG", 576, 56, 208, 92);
    lv_obj_set_style_text_color(ui_card_value(hud_cardHdg), C565(C_CYAN), LV_PART_MAIN);
    lv_obj_set_style_text_color(ui_card_value(hud_cardBrg), C565(C_AMBER), LV_PART_MAIN);

    hud_cardTilt = ui_make_card(scr, "ELEV TILT", 356, 158, 208, 92);
    hud_cardDist = ui_make_card(scr, "DISTANCE", 576, 158, 208, 92);
    hud_cardAlt = ui_make_card(scr, "ALTITUDE", 356, 260, 208, 92);
    hud_cardPwm = ui_make_card(scr, "PWM PAN/TILT", 576, 260, 208, 92);
    lv_obj_set_style_text_color(ui_card_value(hud_cardTilt), C565(C_GREEN), LV_PART_MAIN);
    lv_obj_set_style_text_color(ui_card_value(hud_cardPwm), C565(C_GRAY), LV_PART_MAIN);

    // Botones de accion
    hud_btnHome = ui_make_button(scr, "SET HOME", 356, 366, 208, 98,
                                 C565(C_BORDER), home_pressed_cb, nullptr);
    // PRESS_LOST: el dedo se deslizo fuera del boton; RELEASED: se suelto
    // dentro. Ambos restauran el boton virtual de HOME a 0 (idempotente),
    // igual que el escrutinio por ciclo del HUD artesanal.
    lv_obj_add_event_cb(hud_btnHome, home_released_cb, LV_EVENT_PRESS_LOST, nullptr);
    lv_obj_add_event_cb(hud_btnHome, home_released_cb, LV_EVENT_RELEASED, nullptr);
    hud_btnMenu = ui_make_button(scr, "MENU/CAL", 576, 366, 208, 98,
                                 C565(C_BORDER), menu_pressed_cb, nullptr);
}

// Delta circular en décimas de grado (0..3599).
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

// Timer de la pagina HUD (250 ms = throttle del hud_update artesanal).
static void hud_update_cb(lv_timer_t *t)
{
    (void)t;
    if (ui_current_page != PAGE_HUD) return;

    // Badges
    ui_badge_set(hud_badgeTlm, lostTelemetry ? "NO TLM" : "TLM OK", !lostTelemetry);
    ui_badge_set(hud_badgeGps, gotFix ? "GPS FIX" : "NO FIX", gotFix);
    ui_badge_set(hud_badgeHome, homeSet ? "HOME OK" : "NO HOME", homeSet);

    // Frecuencia de telemetria
    char buf[24];
    snprintf(buf, sizeof(buf), "%2u Hz", (unsigned)telemetry_frequency);
    lv_label_set_text(hud_hzLabel, buf);
    lv_color_t hzCol = (telemetry_frequency >= 10) ? C565(C_GREEN)
                     : (telemetry_frequency > 0 ? C565(C_AMBER) : C565(C_RED));
    lv_obj_set_style_text_color(hud_hzLabel, hzCol, LV_PART_MAIN);

    // Icono wifi (solo si cambian los datos de entrada)
    bool conn = wifi_mgr_is_connected();
    int rssi = wifi_mgr_get_rssi();
    if (conn != lastWifiConn || rssi != lastWifiRssi) {
        lastWifiConn = conn;
        lastWifiRssi = rssi;
        wifi_icon_redraw(conn, rssi);
        lv_obj_invalidate(wifiIconCanvas);
    }

    // Cards de telemetria (mismos formatos que render_hud_page)
    int hdg10 = getHeading(); // décimas de grado (0..3599)
    bool magValid = hud_has_mag() && hdg10 >= 0 && hdg10 < 3600;
    int brg10 = (int)(targetPosition.heading % 3600); // décimas de grado (0..3599)

    if (magValid) snprintf(buf, sizeof(buf), "%3d DEG", hdg10 / 10);
    else snprintf(buf, sizeof(buf), "NO MAG");
    lv_label_set_text(ui_card_value(hud_cardHdg), buf);
    lv_obj_set_style_text_color(ui_card_value(hud_cardHdg),
                                magValid ? C565(C_CYAN) : C565(C_RED), LV_PART_MAIN);

    snprintf(buf, sizeof(buf), "%3u DEG", (unsigned)(brg10 / 10));
    lv_label_set_text(ui_card_value(hud_cardBrg), buf);

    snprintf(buf, sizeof(buf), "%2d DEG", (int)tiltTarget);
    lv_label_set_text(ui_card_value(hud_cardTilt), buf);

    snprintf(buf, sizeof(buf), "%lu M", (unsigned long)targetPosition.distance);
    lv_label_set_text(ui_card_value(hud_cardDist), buf);

    snprintf(buf, sizeof(buf), "%d M", (int)targetPosition.alt);
    lv_label_set_text(ui_card_value(hud_cardAlt), buf);

    snprintf(buf, sizeof(buf), "%u/%u", (unsigned)pwmPan, (unsigned)pwmTilt);
    lv_label_set_text(ui_card_value(hud_cardPwm), buf);

    // Rosa: redraw solo si el rumbo o el bearing cambiaron >= 0.2 grados
    float brgDeg = brg10 * 0.1f;
    if (!roseBuf) return;
    if (hdg_delta(hdg10, lastHdg10) >= 2 || hdg_delta(brg10, lastBrg10) >= 2 ||
        lastHdg10 < 0) {
        lastHdg10 = hdg10;
        lastBrg10 = brg10;
        rose_redraw(hdg10, magValid, brgDeg);
        lv_obj_invalidate(roseCanvas);
    }
}

// ---------------------------------------------------------------------------
// Init / loop
// ---------------------------------------------------------------------------
void ui_lvgl_init(st7701_lcd *lcd, gt911_touch *touch)
{
    uiLcd = lcd;
    uiTouch = touch;

    lv_init();

    // Tick desde millis() (9.6 no trae LV_TICK_CUSTOM; ver docs/spike-lvgl.md).
    lv_tick_set_cb([]() -> uint32_t { return (uint32_t)millis(); });

    // Buffer de render LVGL: franjas 800x24 logicas = 38.400 B internal RAM.
    const uint32_t bufSize = (uint32_t)(LCD_V_RES * UI_STRIP_H * 2);
    uiLvBuf = (uint8_t *)heap_caps_malloc(bufSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!uiLvBuf) uiLvBuf = (uint8_t *)ps_malloc(bufSize);
    if (!uiLvBuf) {
        Serial.println("[ui] ERROR: sin buffer de render LVGL");
        return;
    }
    // Buffer temporal de franja rotada (mismo tamaño máximo): PSRAM.
    uiRotBuf = (uint8_t *)heap_caps_malloc(bufSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!uiRotBuf) uiRotBuf = (uint8_t *)heap_caps_malloc(bufSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!uiRotBuf) {
        Serial.println("[ui] ERROR: sin buffer de rotacion");
        return;
    }

    uiDisp = lv_display_create(LCD_H_RES, LCD_V_RES); // fisico 480x800
    lv_display_set_rotation(uiDisp, LV_DISPLAY_ROTATION_90); // logico 800x480
    lv_display_set_buffers(uiDisp, uiLvBuf, nullptr, bufSize, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(uiDisp, ui_flush_cb);

    uiIndev = lv_indev_create();
    lv_indev_set_type(uiIndev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(uiIndev, ui_touch_read_cb);
    lv_indev_set_ccw(uiIndev); // orientacion por defecto del HUD (CCW)

    // Paginas (la default vacia de lv_display_create queda sin cargar:
    // inofensiva; se sustituye al cargar la HUD).
    build_hud_page();
    ui_build_menu_page();
    ui_build_diag_page();
    ui_build_wifi_page();
    ui_build_cfg_page();
    ui_build_scan_page();
    ui_build_pass_page();

    ui_goto_page(PAGE_HUD);

    lv_timer_create(hud_update_cb, 250, nullptr);
    // Adaptadores: los update de pagina son void(void); lv_timer_cb_t exige
    // lv_timer_t* como argumento.
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_menu_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_cfg_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_diag_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_wifi_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_scan_page(); }, 250, nullptr);
    lv_timer_create([](lv_timer_t *t) { (void)t; ui_update_pass_page(); }, 250, nullptr);

    Serial.printf("[ui] UI LVGL init OK: logico %dx%d rot90, buffer %lu B, partial\n",
                  LCD_V_RES, LCD_H_RES, (unsigned long)bufSize);
}

void ui_lvgl_loop()
{
    lv_timer_handler();
}