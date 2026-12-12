#include <Arduino.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "hud.h"
#include "wifi_manager.h"
#include "audio_ui.h"

extern "C" {
#include "platform.h"
#include "tracker/defines.h"
#include "config/runtime_config.h"
#include "drivers/bus_i2c.h"
#include "drivers/pwm_output.h"

uint16_t hud_get_protocol(void);
void hud_set_protocol(uint16_t proto);
void hud_start_cal_mag(void);
void hud_start_cal_pan(void);
bool hud_is_calibrating_mag(void);
bool hud_is_calibrating_pan(void);
bool hud_has_mag(void);
int16_t hud_get_offset(void);
void hud_set_offset(int16_t off);
void hud_save_config(void);
void hud_offset_step(int16_t delta);
int16_t hud_get_effective_offset(void);
uint32_t hud_get_tlm_baud(void);
uint32_t hud_cycle_tlm_baud(void);
bool hud_feature_enabled(uint32_t mask);
void hud_feature_toggle(uint32_t mask);

extern positionVector_t targetPosition;
extern positionVector_t trackerPosition;
extern float tiltTarget;
extern uint16_t pwmPan;
extern uint16_t pwmTilt;
extern bool gotFix;
extern bool gotTelemetry;
extern bool lostTelemetry;
extern bool homeSet;
extern bool trackingStarted;
extern uint8_t telemetry_frequency;
extern int getHeading(void);
}

#define HUD_W 480
#define HUD_H 800

// RGB565 colors
#define C_BG      0x0841
#define C_PANEL   0x18E3
#define C_BORDER  0x39E7
#define C_WHITE   0xFFFF
#define C_GRAY    0xBDF7
#define C_CYAN    0x07FF
#define C_GREEN   0x07E0
#define C_RED     0xF800
#define C_AMBER   0xFD20
#define C_BTN     0x2124
#define C_BTN_ON  0x041F

static uint16_t *fb = nullptr;

typedef enum {
    PAGE_HUD = 0,
    PAGE_MENU = 1,
    PAGE_DIAG = 2,
    PAGE_WIFI = 3,
    PAGE_CFG = 4,
} hud_page_t;

// u360gts features_e values (config/config.h is not C++-safe: it defines globals)
#define HUD_FEAT_EASING     (1u << 9)
#define HUD_FEAT_NOPID      (1u << 10)
#define HUD_FEAT_EPS        (1u << 12)
#define HUD_FEAT_AUTODETECT (1u << 14)

static hud_page_t currentPage = PAGE_HUD;
static bool wasTouched = false;
static char statusBanner[40] = "READY";
static uint32_t bannerUntilMs = 0;

typedef struct {
    uint16_t flag;
    const char *name;
} proto_entry_t;

static const proto_entry_t protoList[] = {
    { TP_MAVLINK,       "MAVLINK" },
    { TP_FRSKY_D,       "FRSKY D" },
    { TP_FRSKY_X,       "FRSKY X" },
    { TP_LTM,           "LTM" },
    { TP_CROSSFIRE,     "CROSSFIRE" },
    { TP_MFD,           "MFD" },
    { TP_GPS_TELEMETRY, "GPS TLM" },
    { TP_RVOSD,         "RVOSD" },
    { TP_PITLAB,        "PITLAB" },
};
#define PROTO_COUNT (sizeof(protoList) / sizeof(protoList[0]))

static const char *get_proto_name(uint16_t proto)
{
    for (size_t i = 0; i < PROTO_COUNT; i++) {
        if (protoList[i].flag == proto) return protoList[i].name;
    }
    return "CUSTOM";
}

// Compact 5x7 font for ASCII 0x20 (' ') .. 0x5F ('_')
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40},
};

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > HUD_W) w = HUD_W - x;
    if (y + h > HUD_H) h = HUD_H - y;
    if (w <= 0 || h <= 0) return;

    for (int row = y; row < y + h; row++) {
        uint16_t *p = &fb[row * HUD_W + x];
        for (int col = 0; col < w; col++) {
            p[col] = c;
        }
    }
}

static void draw_rect(int x, int y, int w, int h, uint16_t c)
{
    fill_rect(x, y, w, 2, c);
    fill_rect(x, y + h - 2, w, 2, c);
    fill_rect(x, y, 2, h, c);
    fill_rect(x + w - 2, y, 2, h, c);
}

static void draw_line(int x0, int y0, int x1, int y1, uint16_t c, int thickness)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    while (true) {
        fill_rect(x0 - thickness / 2, y0 - thickness / 2, thickness, thickness, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void draw_circle(int cx, int cy, int r, uint16_t c)
{
    for (int a = 0; a < 360; a++) {
        float rad = a * 3.1415926f / 180.0f;
        int x = cx + (int)(sinf(rad) * r);
        int y = cy - (int)(cosf(rad) * r);
        fill_rect(x - 1, y - 1, 2, 2, c);
    }
}

static void draw_char(int x, int y, char ch, uint16_t c, int scale)
{
    if (ch >= 'a' && ch <= 'z') ch -= 32;
    if (ch < 0x20 || ch > 0x5F) ch = '?';
    const uint8_t *glyph = font5x7[ch - 0x20];
    for (int col = 0; col < 5; col++) {
        uint8_t bits = glyph[col];
        for (int row = 0; row < 7; row++) {
            if (bits & (1 << row)) {
                fill_rect(x + col * scale, y + row * scale, scale, scale, c);
            }
        }
    }
}

static void draw_wifi_icon(int cx, int cy, bool connected, int rssi)
{
    uint16_t activeCol = !connected ? C_RED : (rssi >= -75 ? C_GREEN : C_AMBER);
    int bars = !connected ? 3 : (rssi >= -75 ? 3 : 2);

    // Center dot
    fill_rect(cx - 2, cy - 2, 5, 5, activeCol);

    // Three upward Wi-Fi arcs (-48 deg to +48 deg)
    const int radii[3] = {7, 13, 19};
    for (int b = 0; b < 3; b++) {
        uint16_t col = (b < bars) ? activeCol : C_BORDER;
        int r = radii[b];
        for (int a = -48; a <= 48; a += 3) {
            float rad = a * 3.1415926f / 180.0f;
            int px = cx + (int)roundf(sinf(rad) * r);
            int py = cy - (int)roundf(cosf(rad) * r);
            fill_rect(px - 1, py - 1, 2, 2, col);
        }
    }

    if (!connected) {
        draw_line(cx - 12, cy, cx + 12, cy - 20, C_RED, 2);
    }
}

static void draw_text(int x, int y, const char *s, uint16_t c, int scale)
{
    while (*s) {
        draw_char(x, y, *s, c, scale);
        x += 6 * scale;
        s++;
    }
}

static void draw_badge(int x, int y, int w, const char *label, bool ok)
{
    uint16_t bg = ok ? 0x0340 : 0x5000;
    uint16_t border = ok ? C_GREEN : C_RED;
    fill_rect(x, y, w, 34, bg);
    draw_rect(x, y, w, 34, border);
    draw_text(x + 12, y + 10, label, C_WHITE, 2);
}

static void draw_card(int x, int y, int w, int h, const char *title, const char *val, uint16_t valColor)
{
    fill_rect(x, y, w, h, C_PANEL);
    draw_rect(x, y, w, h, C_BORDER);
    draw_text(x + 14, y + 12, title, C_GRAY, 2);
    draw_text(x + 14, y + 42, val, valColor, 4);
}

static int flashBtnId = -1;
static uint32_t flashUntilMs = 0;

static void trigger_flash(int id)
{
    flashBtnId = id;
    flashUntilMs = millis() + 2000;
    if (id == 1 || id == 16) {
        audio_play_confirm();
    } else {
        audio_play_tap();
    }
}

static bool is_flashing(int id)
{
    return (flashBtnId == id) && ((int32_t)(flashUntilMs - millis()) > 0);
}

static void fill_round_rect(int x, int y, int w, int h, int r, uint16_t c)
{
    if (r <= 0) { fill_rect(x, y, w, h, c); return; }
    if (r * 2 > w) r = w / 2;
    if (r * 2 > h) r = h / 2;
    fill_rect(x + r, y, w - 2 * r, h, c);
    fill_rect(x, y + r, r, h - 2 * r, c);
    fill_rect(x + w - r, y + r, r, h - 2 * r, c);
    for (int dy = 0; dy < r; dy++) {
        int dx = (int)(r - sqrtf((float)(r * r - (r - dy) * (r - dy))));
        fill_rect(x + dx, y + dy, w - 2 * dx, 1, c);
        fill_rect(x + dx, y + h - 1 - dy, w - 2 * dx, 1, c);
    }
}

static void draw_round_rect(int x, int y, int w, int h, int r, uint16_t c)
{
    if (r <= 0) { draw_rect(x, y, w, h, c); return; }
    if (r * 2 > w) r = w / 2;
    if (r * 2 > h) r = h / 2;
    fill_rect(x + r, y, w - 2 * r, 2, c);
    fill_rect(x + r, y + h - 2, w - 2 * r, 2, c);
    fill_rect(x, y + r, 2, h - 2 * r, c);
    fill_rect(x + w - 2, y + r, 2, h - 2 * r, c);
    for (int dy = 0; dy < r; dy++) {
        int dx = (int)(r - sqrtf((float)(r * r - (r - dy) * (r - dy))));
        fill_rect(x + dx, y + dy, 2, 2, c);
        fill_rect(x + w - 2 - dx, y + dy, 2, 2, c);
        fill_rect(x + dx, y + h - 2 - dy, 2, 2, c);
        fill_rect(x + w - 2 - dx, y + h - 2 - dy, 2, 2, c);
    }
}

static void draw_button(int x, int y, int w, int h, const char *label, uint16_t accent, bool pressed, int btnId, int fontScale)
{
    bool greenActive = is_flashing(btnId);
    uint16_t bg = greenActive ? 0x03E0 : (pressed ? C_BTN_ON : C_BTN);
    uint16_t border = greenActive ? C_GREEN : (pressed ? C_CYAN : accent);
    fill_round_rect(x, y, w, h, 14, bg);
    draw_round_rect(x, y, w, h, 14, border);
    int tw = (int)strlen(label) * 6 * fontScale;
    int tx = x + (w - tw) / 2;
    int ty = y + (h - 7 * fontScale) / 2;
    draw_text(tx, ty, label, C_WHITE, fontScale);
}

static bool hit(uint16_t tx, uint16_t ty, int x, int y, int w, int h)
{
    return (tx >= x && tx <= x + w && ty >= y && ty <= y + h);
}

static void set_banner(const char *msg)
{
    snprintf(statusBanner, sizeof(statusBanner), "%s", msg);
    bannerUntilMs = millis() + 3000;
}

void hud_init(st7701_lcd *lcd)
{
    (void)lcd;
    if (!fb) {
        fb = (uint16_t *)heap_caps_malloc(HUD_W * HUD_H * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!fb) {
            fb = (uint16_t *)ps_malloc(HUD_W * HUD_H * sizeof(uint16_t));
        }
    }
}

static void render_hud_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    bool homePressed = touched && hit(tx, ty, 16, 668, 218, 108);
    bool menuPressed = touched && hit(tx, ty, 246, 668, 218, 108);

    esp32_virtual_home_btn = homePressed ? 1 : 0;
    esp32_virtual_menu_btn = 0;

    if (tap && homePressed) {
        trigger_flash(1);
    }
    if (tap && menuPressed) {
        trigger_flash(2);
        currentPage = PAGE_MENU;
        return;
    }

    draw_text(16, 18, "U360GTS ESP32-P4", C_WHITE, 2);
    draw_wifi_icon(344, 34, wifi_mgr_is_connected(), wifi_mgr_get_rssi());
    char hzBuf[16];
    snprintf(hzBuf, sizeof(hzBuf), "%2u Hz", (unsigned)telemetry_frequency);
    uint16_t hzCol = (telemetry_frequency >= 10) ? C_GREEN : (telemetry_frequency > 0 ? C_AMBER : C_RED);
    draw_text(374, 14, hzBuf, hzCol, 3);
    bool tlmOk = !lostTelemetry;
    draw_badge(16, 46, 138, tlmOk ? "TLM OK" : "NO TLM", tlmOk);
    draw_badge(170, 46, 138, gotFix ? "GPS FIX" : "NO FIX", gotFix);
    draw_badge(324, 46, 140, homeSet ? "HOME OK" : "NO HOME", homeSet);

    int cx = 240, cy = 218, r = 108;
    draw_circle(cx, cy, r, C_BORDER);
    draw_circle(cx, cy, r - 35, 0x2104);
    draw_text(cx - 6, cy - r - 18, "N", C_GRAY, 2);
    draw_text(cx + r + 8, cy - 6, "E", C_GRAY, 2);
    draw_text(cx - 6, cy + r + 6, "S", C_GRAY, 2);
    draw_text(cx - r - 18, cy - 6, "W", C_GRAY, 2);

    int hdg10 = getHeading(); // tenths of a degree (0..3599)
    bool magValid = hud_has_mag() && hdg10 >= 0 && hdg10 < 3600;
    float hdgDeg = hdg10 * 0.1f;
    if (magValid) {
        float hdgRad = hdgDeg * 3.1415926f / 180.0f;
        draw_line(cx, cy, cx + (int)(sinf(hdgRad) * (r - 12)), cy - (int)(cosf(hdgRad) * (r - 12)), C_CYAN, 4);
    }

    float brgDeg = (targetPosition.heading % 3600) * 0.1f;
    float brgRad = brgDeg * 3.1415926f / 180.0f;
    draw_line(cx, cy, cx + (int)(sinf(brgRad) * (r - 6)), cy - (int)(cosf(brgRad) * (r - 6)), C_AMBER, 4);
    fill_rect(cx - 5, cy - 5, 10, 10, C_WHITE);

    char buf[32];
    if (magValid) snprintf(buf, sizeof(buf), "%3d DEG", hdg10 / 10);
    else snprintf(buf, sizeof(buf), "NO MAG");
    draw_card(16, 360, 218, 92, "TRACKER HDG", buf, magValid ? C_CYAN : C_RED);

    snprintf(buf, sizeof(buf), "%3u DEG", (unsigned)((targetPosition.heading % 3600) / 10));
    draw_card(246, 360, 218, 92, "TARGET BRG", buf, C_AMBER);

    snprintf(buf, sizeof(buf), "%2d DEG", (int)tiltTarget);
    draw_card(16, 464, 218, 92, "ELEV TILT", buf, C_GREEN);

    snprintf(buf, sizeof(buf), "%lu M", (unsigned long)targetPosition.distance);
    draw_card(246, 464, 218, 92, "DISTANCE", buf, C_WHITE);

    snprintf(buf, sizeof(buf), "%d M", (int)targetPosition.alt);
    draw_card(16, 568, 218, 84, "ALTITUDE", buf, C_WHITE);

    snprintf(buf, sizeof(buf), "%u/%u", (unsigned)pwmPan, (unsigned)pwmTilt);
    draw_card(246, 568, 218, 84, "PWM PAN/TILT", buf, C_GRAY);

    draw_button(16, 668, 218, 108, "SET HOME", C_BORDER, homePressed, 1, 2);
    draw_button(246, 668, 218, 108, "MENU/CAL", C_BORDER, menuPressed, 2, 2);
}

static void render_menu_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    esp32_virtual_home_btn = 0;
    esp32_virtual_menu_btn = 0;

    draw_text(16, 16, "MENU / CALIBRATION", C_WHITE, 3);

    const char *banner = statusBanner;
    uint16_t bannerCol = C_CYAN;
    if (hud_is_calibrating_mag()) { banner = "CALIBRATING MAG..."; bannerCol = C_AMBER; }
    else if (hud_is_calibrating_pan()) { banner = "CALIBRATING PAN..."; bannerCol = C_AMBER; }
    else if ((int32_t)(millis() - bannerUntilMs) > 0) {
        snprintf(statusBanner, sizeof(statusBanner), "TELEMETRIA: %s", get_proto_name(hud_get_protocol()));
        banner = statusBanner;
        bannerCol = C_GRAY;
    }
    fill_rect(16, 54, 448, 42, C_PANEL);
    draw_rect(16, 54, 448, 42, bannerCol);
    draw_text(28, 66, banner, bannerCol, 2);

    bool b1 = touched && hit(tx, ty, 16, 104, 448, 74);
    bool b2 = touched && hit(tx, ty, 16, 190, 448, 74);
    bool b3 = touched && hit(tx, ty, 16, 276, 448, 74);
    bool b4 = touched && hit(tx, ty, 16, 362, 448, 74);
    bool b5 = touched && hit(tx, ty, 16, 448, 448, 74);
    bool b6 = touched && hit(tx, ty, 16, 534, 448, 74);
    bool b7 = touched && hit(tx, ty, 16, 668, 218, 108);
    bool b8 = touched && hit(tx, ty, 246, 668, 218, 108);

    if (tap) {
        if (b1) {
            trigger_flash(11);
            hud_start_cal_mag();
            set_banner("MAG CAL STARTED");
        } else if (b2) {
            trigger_flash(12);
            hud_start_cal_pan();
            set_banner("PAN CAL STARTED");
        } else if (b3) {
            trigger_flash(13);
            uint16_t cur = hud_get_protocol();
            size_t nextIdx = 0;
            for (size_t i = 0; i < PROTO_COUNT; i++) {
                if (protoList[i].flag == cur) {
                    nextIdx = (i + 1) % PROTO_COUNT;
                    break;
                }
            }
            hud_set_protocol(protoList[nextIdx].flag);
            set_banner(protoList[nextIdx].name);
        } else if (b4) {
            trigger_flash(14);
            currentPage = PAGE_WIFI;
            return;
        } else if (b5) {
            trigger_flash(15);
            currentPage = PAGE_DIAG;
            return;
        } else if (b6) {
            trigger_flash(16);
            hud_save_config();
            set_banner("SAVED TO NVS!");
        } else if (b7) {
            trigger_flash(17);
            currentPage = PAGE_HUD;
            return;
        } else if (b8) {
            trigger_flash(18);
            currentPage = PAGE_CFG;
            return;
        }
    }

    char protoBtn[36];
    snprintf(protoBtn, sizeof(protoBtn), "TELEMETRIA: %s", get_proto_name(hud_get_protocol()));

    char wifiBtn[36];
    const char *wTarget = (wifi_mgr_get_target() == WIFI_TARGET_ELRS) ? "ELRS" : "MLRS";
    if (wifi_mgr_is_connected()) {
        snprintf(wifiBtn, sizeof(wifiBtn), "WIFI %s: OK (%ddBm)", wTarget, wifi_mgr_get_rssi());
    } else {
        snprintf(wifiBtn, sizeof(wifiBtn), "WIFI %s: CONECTANDO", wTarget);
    }

    draw_button(16, 104, 448, 74, "CAL COMPASS (MAG)", C_AMBER, b1, 11, 2);
    draw_button(16, 190, 448, 74, "CAL PAN SERVO", C_AMBER, b2, 12, 2);
    draw_button(16, 276, 448, 74, protoBtn, C_CYAN, b3, 13, 2);
    draw_button(16, 362, 448, 74, wifiBtn, wifi_mgr_is_connected() ? C_GREEN : C_AMBER, b4, 14, 2);
    draw_button(16, 448, 448, 74, "DIAG / SERVO TEST", C_BORDER, b5, 15, 2);
    draw_button(16, 534, 448, 74, "SAVE CONFIG (NVS)", C_GREEN, b6, 16, 2);
    draw_button(16, 668, 218, 108, "< BACK TO HUD", C_BORDER, b7, 17, 2);
    draw_button(246, 668, 218, 108, "SETTINGS", C_CYAN, b8, 18, 2);
}

static void draw_toggle(int x, int y, int w, int h, const char *name, bool on, bool pressed, int id)
{
    char lbl[32];
    snprintf(lbl, sizeof(lbl), "%s: %s", name, on ? "ON" : "OFF");
    draw_button(x, y, w, h, lbl, on ? C_GREEN : C_BORDER, pressed, id, 2);
}

static void render_cfg_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    esp32_virtual_home_btn = 0;
    esp32_virtual_menu_btn = 0;

    draw_text(16, 16, "SETTINGS", C_WHITE, 3);
    if ((int32_t)(millis() - bannerUntilMs) < 0) {
        draw_text(190, 22, statusBanner, C_CYAN, 2);
    }

    bool oMinus = touched && hit(tx, ty, 16, 84, 110, 96);
    bool oPlus  = touched && hit(tx, ty, 354, 84, 110, 96);
    bool baud   = touched && hit(tx, ty, 16, 192, 448, 74);
    bool tEas   = touched && hit(tx, ty, 16, 278, 218, 74);
    bool tEps   = touched && hit(tx, ty, 246, 278, 218, 74);
    bool tNop   = touched && hit(tx, ty, 16, 364, 218, 74);
    bool tAut   = touched && hit(tx, ty, 246, 364, 218, 74);
    bool save   = touched && hit(tx, ty, 16, 450, 448, 74);
    bool back   = touched && hit(tx, ty, 16, 668, 448, 108);
    bool tAp    = touched && hit(tx, ty, 16, 534, 218, 54);
    bool tTx    = touched && hit(tx, ty, 246, 534, 218, 54);

    if (tap) {
        if (tAp)         { trigger_flash(51); wifi_mgr_set_ap_enabled(!wifi_mgr_get_ap_enabled()); }
        else if (tTx)    { trigger_flash(52); wifi_mgr_cycle_txpower(); }
        else if (oMinus)      { trigger_flash(41); hud_offset_step(-1); }
        else if (oPlus)  { trigger_flash(42); hud_offset_step(1); }
        else if (baud)   { trigger_flash(43); hud_cycle_tlm_baud(); }
        else if (tEas)   { trigger_flash(44); hud_feature_toggle(HUD_FEAT_EASING); }
        else if (tEps)   { trigger_flash(45); hud_feature_toggle(HUD_FEAT_EPS); }
        else if (tNop)   { trigger_flash(46); hud_feature_toggle(HUD_FEAT_NOPID); }
        else if (tAut)   { trigger_flash(47); hud_feature_toggle(HUD_FEAT_AUTODETECT); }
        else if (save)   { trigger_flash(49); hud_save_config(); set_banner("SAVED TO NVS!"); }
        else if (back)   { trigger_flash(50); currentPage = PAGE_MENU; return; }
    }

    draw_button(16, 84, 110, 96, "OFF -", C_BORDER, oMinus, 41, 2);
    fill_rect(134, 84, 212, 96, C_PANEL);
    draw_rect(134, 84, 212, 96, C_BORDER);
    char buf[48];
    snprintf(buf, sizeof(buf), "OFFSET %d", (int)hud_get_offset());
    draw_text(134 + (212 - (int)strlen(buf) * 18) / 2, 100, buf, C_AMBER, 3);
    snprintf(buf, sizeof(buf), "efectivo %d", (int)hud_get_effective_offset());
    draw_text(134 + (212 - (int)strlen(buf) * 12) / 2, 144, buf, C_GRAY, 2);
    draw_button(354, 84, 110, 96, "OFF +", C_BORDER, oPlus, 42, 2);

    snprintf(buf, sizeof(buf), "TLM BAUD UART1: %lu", (unsigned long)hud_get_tlm_baud());
    draw_button(16, 192, 448, 74, buf, C_CYAN, baud, 43, 2);

    draw_toggle(16, 278, 218, 74, "EASING", hud_feature_enabled(HUD_FEAT_EASING), tEas, 44);
    draw_toggle(246, 278, 218, 74, "EPS", hud_feature_enabled(HUD_FEAT_EPS), tEps, 45);
    draw_toggle(16, 364, 218, 74, "NOPID", hud_feature_enabled(HUD_FEAT_NOPID), tNop, 46);
    draw_toggle(246, 364, 218, 74, "AUTODETECT", hud_feature_enabled(HUD_FEAT_AUTODETECT), tAut, 47);
    draw_button(16, 450, 448, 74, "SAVE CONFIG (NVS)", C_GREEN, save, 49, 2);

    char apBtn[24], txBtn[24];
    snprintf(apBtn, sizeof(apBtn), "AP PROPIO: %s", wifi_mgr_get_ap_enabled() ? "ON" : "OFF");
    snprintf(txBtn, sizeof(txBtn), "TX WIFI %.1fdBm", wifi_mgr_get_txpower_dbm());
    draw_button(16, 534, 218, 54, apBtn, wifi_mgr_get_ap_enabled() ? C_GREEN : C_BORDER, tAp, 51, 2);
    draw_button(246, 534, 218, 54, txBtn, C_AMBER, tTx, 52, 2);

    int apc = wifi_mgr_get_ap_clients();
    snprintf(buf, sizeof(buf), "%s: %d cli  UDP %u: %lu", wifi_mgr_get_ap_ssid(), apc < 0 ? 0 : apc,
             (unsigned)wifi_mgr_get_fwd_port(), (unsigned long)wifi_mgr_get_fwd_packets());
    draw_text(16, 600, buf, C_CYAN, 2);
    snprintf(buf, sizeof(buf), "Cortes ELRS: %lu  motivo: %u",
             (unsigned long)wifi_mgr_get_sta_drops(), (unsigned)wifi_mgr_get_sta_last_reason());
    draw_text(16, 630, buf, wifi_mgr_get_sta_drops() ? C_AMBER : C_GRAY, 2);

    draw_button(16, 668, 448, 108, "< BACK TO MENU", C_BORDER, back, 50, 2);
}

static void render_diag_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    draw_text(16, 16, "DIAG / SERVOS & PINS", C_WHITE, 3);

    fill_rect(16, 56, 448, 172, C_PANEL);
    draw_rect(16, 56, 448, 172, C_BORDER);
    draw_text(28, 70,  "JP1 PINS (3.3V ONLY):", C_CYAN, 2);
    draw_text(28, 98,  "PAN:28  TILT:29  BEEP:51", C_WHITE, 2);
    draw_text(28, 126, "MAG I2C: 30/31   LED:52", C_WHITE, 2);
    draw_text(28, 154, "TLM UART:32/33   GPS:49/50", C_WHITE, 2);
    char info[48];
    snprintf(info, sizeof(info), "MAG:%s I2C ERR:%u", hud_has_mag() ? "OK" : "NO", (unsigned)i2cGetErrorCounter());
    draw_text(28, 188, info, hud_has_mag() ? C_GREEN : C_AMBER, 2);

    char offBuf[32];
    snprintf(offBuf, sizeof(offBuf), "OFFSET: %d DEG", (int)hud_get_offset());
    draw_text(24, 250, offBuf, C_WHITE, 3);

    bool om = touched && hit(tx, ty, 16, 290, 218, 76);
    bool op = touched && hit(tx, ty, 246, 290, 218, 76);
    bool p1 = touched && hit(tx, ty, 16, 388, 140, 80);
    bool p2 = touched && hit(tx, ty, 170, 388, 140, 80);
    bool p3 = touched && hit(tx, ty, 324, 388, 140, 80);
    bool t1 = touched && hit(tx, ty, 16, 488, 140, 80);
    bool t2 = touched && hit(tx, ty, 170, 488, 140, 80);
    bool t3 = touched && hit(tx, ty, 324, 488, 140, 80);
    bool bk = touched && hit(tx, ty, 16, 668, 448, 108);

    if (tap) {
        if (om) { trigger_flash(21); hud_set_offset((hud_get_offset() - 5 + 360) % 360); }
        else if (op) { trigger_flash(22); hud_set_offset((hud_get_offset() + 5) % 360); }
        else if (p1) { trigger_flash(23); pwmPan = 1200; pwmWriteServo(0, 1200); }
        else if (p2) { trigger_flash(24); pwmPan = 1500; pwmWriteServo(0, 1500); }
        else if (p3) { trigger_flash(25); pwmPan = 1800; pwmWriteServo(0, 1800); }
        else if (t1) { trigger_flash(26); pwmTilt = 1000; pwmWriteServo(1, 1000); }
        else if (t2) { trigger_flash(27); pwmTilt = 1500; pwmWriteServo(1, 1500); }
        else if (t3) { trigger_flash(28); pwmTilt = 2000; pwmWriteServo(1, 2000); }
        else if (bk) { trigger_flash(29); currentPage = PAGE_MENU; return; }
    }

    draw_button(16, 290, 218, 76, "OFFSET -5", C_BORDER, om, 21, 2);
    draw_button(246, 290, 218, 76, "OFFSET +5", C_BORDER, op, 22, 2);

    draw_button(16, 388, 140, 80, "PAN 1200", C_CYAN, p1, 23, 2);
    draw_button(170, 388, 140, 80, "PAN 1500", C_CYAN, p2, 24, 2);
    draw_button(324, 388, 140, 80, "PAN 1800", C_CYAN, p3, 25, 2);

    draw_button(16, 488, 140, 80, "TILT 1000", C_GREEN, t1, 26, 2);
    draw_button(170, 488, 140, 80, "TILT 1500", C_GREEN, t2, 27, 2);
    draw_button(324, 488, 140, 80, "TILT 2000", C_GREEN, t3, 28, 2);

    draw_button(16, 668, 448, 108, "< BACK TO MENU", C_BORDER, bk, 29, 2);
}

static void render_wifi_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    draw_text(16, 16, "WIFI / TELEMETRY LINK", C_WHITE, 3);

    bool conn = wifi_mgr_is_connected();
    char ipBuf[24];
    wifi_mgr_get_ip(ipBuf, sizeof(ipBuf));

    fill_round_rect(16, 56, 448, 224, 14, C_PANEL);
    draw_round_rect(16, 56, 448, 224, 14, conn ? C_GREEN : C_AMBER);

    char line[64];
    snprintf(line, sizeof(line), "ESTADO: %s", conn ? "CONECTADO" : "BUSCANDO...");
    draw_text(28, 74, line, conn ? C_GREEN : C_AMBER, 2);

    snprintf(line, sizeof(line), "MODO:   %s", (wifi_mgr_get_target() == WIFI_TARGET_ELRS) ? "ELRS BACKPACK" : "MLRS AP UDP");
    draw_text(28, 106, line, C_CYAN, 2);

    snprintf(line, sizeof(line), "SSID: %s", wifi_mgr_get_target_ssid());
    draw_text(28, 138, line, C_WHITE, 2);

    snprintf(line, sizeof(line), "IP:     %s", ipBuf);
    draw_text(28, 170, line, C_WHITE, 2);

    snprintf(line, sizeof(line), "RSSI:   %d dBm", wifi_mgr_get_rssi());
    draw_text(28, 202, line, C_WHITE, 2);

    snprintf(line, sizeof(line), "UDP RX: %lu PKTS (5005/14550)", (unsigned long)wifi_mgr_get_udp_packets());
    draw_text(28, 234, line, C_GRAY, 2);

    bool w1 = touched && hit(tx, ty, 16, 304, 448, 84);
    bool w2 = touched && hit(tx, ty, 16, 404, 448, 84);
    bool w3 = touched && hit(tx, ty, 16, 504, 448, 84);
    bool bk = touched && hit(tx, ty, 16, 668, 448, 108);

    if (tap) {
        if (w1) { trigger_flash(31); wifi_mgr_set_target(WIFI_TARGET_ELRS); }
        else if (w2) { trigger_flash(32); wifi_mgr_set_target(WIFI_TARGET_MLRS); }
        else if (w3) { trigger_flash(33); wifi_mgr_reconnect(); }
        else if (bk) { trigger_flash(34); currentPage = PAGE_MENU; return; }
    }

    draw_button(16, 304, 448, 84, "USAR ELRS BACKPACK", (wifi_mgr_get_target() == WIFI_TARGET_ELRS) ? C_CYAN : C_BORDER, w1, 31, 2);
    draw_button(16, 404, 448, 84, "USAR MLRS AP UDP", (wifi_mgr_get_target() == WIFI_TARGET_MLRS) ? C_CYAN : C_BORDER, w2, 32, 2);
    draw_button(16, 504, 448, 84, "RECONECTAR WIFI", C_AMBER, w3, 33, 2);
    draw_button(16, 668, 448, 108, "< BACK TO MENU", C_BORDER, bk, 34, 2);
}

static uint32_t lastDrawMs = 0;

void hud_update(st7701_lcd *lcd, gt911_touch *touch)
{
    if (!fb || !lcd) return;

    uint16_t tx = 0, ty = 0;
    bool touched = touch && touch->getTouch(&tx, &ty);
    bool tap = touched && !wasTouched;
    bool release = !touched && wasTouched;
    wasTouched = touched;

    uint32_t now = millis();
    if (!tap && !release && (now - lastDrawMs < 250)) {
        return;
    }
    lastDrawMs = now;

    fill_rect(0, 0, HUD_W, HUD_H, C_BG);

    if (currentPage == PAGE_HUD) {
        render_hud_page(touched, tap, tx, ty);
    } else if (currentPage == PAGE_MENU) {
        render_menu_page(touched, tap, tx, ty);
    } else if (currentPage == PAGE_WIFI) {
        render_wifi_page(touched, tap, tx, ty);
    } else if (currentPage == PAGE_CFG) {
        render_cfg_page(touched, tap, tx, ty);
    } else {
        render_diag_page(touched, tap, tx, ty);
    }

    lcd->lcd_draw_bitmap(0, 0, HUD_W, HUD_H, fb);
}
