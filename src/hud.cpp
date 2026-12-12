#include <Arduino.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "hud.h"
#include "display_thmi.h"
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

// u360gts features_e values (config/config.h is not C++-safe: it defines globals)
#define HUD_FEAT_VBAT       (1u << 0)
#define HUD_FEAT_EASING     (1u << 9)
#define HUD_FEAT_NOPID      (1u << 10)
#define HUD_FEAT_EPS        (1u << 12)
#define HUD_FEAT_AUTODETECT (1u << 14)

#define HUD_W 320
#define HUD_H 240

// RGB565 high-contrast colors for 2.8" T-HMI
#define C_BG      0x0000
#define C_PANEL   0x10A2
#define C_BORDER  0x7BEF
#define C_WHITE   0xFFFF
#define C_GRAY    0xE71C
#define C_CYAN    0x07FF
#define C_GREEN   0x07E0
#define C_RED     0xF800
#define C_AMBER   0xFFE0
#define C_BTN     0x18E3
#define C_BTN_ON  0x041F

static uint16_t *fb = nullptr;

typedef enum {
    PAGE_HUD = 0,
    PAGE_MENU = 1,
    PAGE_DIAG = 2,
    PAGE_WIFI = 3,
    PAGE_CFG = 4,
} hud_page_t;

static uint32_t batteryMv = 0;

void hud_set_battery_mv(uint32_t mv)
{
    batteryMv = mv;
}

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
    fill_rect(x, y, w, 1, c);
    fill_rect(x, y + h - 1, w, 1, c);
    fill_rect(x, y, 1, h, c);
    fill_rect(x + w - 1, y, 1, h, c);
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
    for (int a = 0; a < 360; a += 2) {
        float rad = a * 3.1415926f / 180.0f;
        int x = cx + (int)(sinf(rad) * r);
        int y = cy - (int)(cosf(rad) * r);
        fill_rect(x, y, 2, 2, c);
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

    fill_rect(cx - 1, cy - 1, 3, 3, activeCol);

    const int radii[3] = {4, 8, 12};
    for (int b = 0; b < 3; b++) {
        uint16_t col = (b < bars) ? activeCol : C_BORDER;
        int r = radii[b];
        for (int a = -48; a <= 48; a += 6) {
            float rad = a * 3.1415926f / 180.0f;
            int px = cx + (int)roundf(sinf(rad) * r);
            int py = cy - (int)roundf(cosf(rad) * r);
            fill_rect(px, py, 2, 2, col);
        }
    }

    if (!connected) {
        draw_line(cx - 8, cy, cx + 8, cy - 12, C_RED, 2);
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
    uint16_t bg = ok ? 0x0320 : 0x4000;
    uint16_t fg = ok ? C_GREEN : C_RED;
    fill_rect(x, y, w, 16, bg);
    draw_rect(x, y, w, 16, fg);
    int tw = (int)strlen(label) * 6;
    draw_text(x + (w - tw) / 2, y + 5, label, fg, 1);
}

static void draw_card(int x, int y, int w, int h, const char *title, const char *val, uint16_t valCol)
{
    fill_rect(x, y, w, h, C_PANEL);
    draw_rect(x, y, w, h, C_BORDER);
    draw_text(x + 5, y + 4, title, C_GRAY, 1);
    draw_text(x + 5, y + 16, val, valCol, 2);
}

static uint8_t flashBtnId = 0;
static uint32_t flashUntilMs = 0;

static void trigger_flash(uint8_t id)
{
    flashBtnId = id;
    flashUntilMs = millis() + 400;
    audio_ui_play_tap();
}

static void fill_round_rect(int x, int y, int w, int h, int r, uint16_t c)
{
    if (r <= 0 || r * 2 > w || r * 2 > h) {
        fill_rect(x, y, w, h, c);
        return;
    }
    fill_rect(x + r, y, w - 2 * r, h, c);
    fill_rect(x, y + r, r, h - 2 * r, c);
    fill_rect(x + w - r, y + r, r, h - 2 * r, c);
    for (int dy = 0; dy < r; dy++) {
        int dx = r - (int)sqrtf((float)(r * r - (r - dy) * (r - dy)));
        fill_rect(x + dx, y + dy, w - 2 * dx, 1, c);
        fill_rect(x + dx, y + h - 1 - dy, w - 2 * dx, 1, c);
    }
}

static void draw_round_rect(int x, int y, int w, int h, int r, uint16_t c)
{
    fill_rect(x + r, y, w - 2 * r, 1, c);
    fill_rect(x + r, y + h - 1, w - 2 * r, 1, c);
    fill_rect(x, y + r, 1, h - 2 * r, c);
    fill_rect(x + w - 1, y + r, 1, h - 2 * r, c);
    for (int dy = 0; dy < r; dy++) {
        int dx = r - (int)sqrtf((float)(r * r - (r - dy) * (r - dy)));
        fill_rect(x + dx, y + dy, 2, 1, c);
        fill_rect(x + w - 2 - dx, y + dy, 2, 1, c);
        fill_rect(x + dx, y + h - 1 - dy, 2, 1, c);
        fill_rect(x + w - 2 - dx, y + h - 1 - dy, 2, 1, c);
    }
}

static void draw_button(int x, int y, int w, int h, const char *label, uint16_t accent, bool pressed, uint8_t btnId = 0, int scale = 1)
{
    bool flashing = (btnId != 0 && flashBtnId == btnId && (int32_t)(flashUntilMs - millis()) > 0);
    uint16_t bg = flashing ? 0x0540 : (pressed ? C_BTN_ON : C_BTN);
    uint16_t border = flashing ? C_GREEN : (pressed ? C_CYAN : accent);
    int r = (h >= 36) ? 8 : 6;
    fill_round_rect(x, y, w, h, r, bg);
    draw_round_rect(x, y, w, h, r, border);
    int tw = (int)strlen(label) * 6 * scale;
    int th = 7 * scale;
    draw_text(x + (w - tw) / 2, y + (h - th) / 2, label, C_WHITE, scale);
}

static bool hit(uint16_t tx, uint16_t ty, int x, int y, int w, int h)
{
    return (tx >= x && tx < (x + w) && ty >= y && ty < (y + h));
}

static void set_banner(const char *msg)
{
    snprintf(statusBanner, sizeof(statusBanner), "%s", msg);
    bannerUntilMs = millis() + 2500;
}

void hud_init(void)
{
    fb = (uint16_t *)ps_malloc(HUD_W * HUD_H * sizeof(uint16_t));
    if (!fb) {
        fb = (uint16_t *)malloc(HUD_W * HUD_H * sizeof(uint16_t));
    }
    if (fb) {
        memset(fb, 0, HUD_W * HUD_H * sizeof(uint16_t));
    }
}

static void render_hud_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    bool homePressed = touched && hit(tx, ty, 6, 192, 151, 42);
    bool menuPressed = touched && hit(tx, ty, 163, 192, 151, 42);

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

    draw_text(6, 7, "U360GTS S3", C_WHITE, 1);
    {
        char batBuf[16];
        uint16_t batCol;
        if (batteryMv < 2500) {
            snprintf(batBuf, sizeof(batBuf), "BAT --");
            batCol = C_GRAY;
        } else {
            snprintf(batBuf, sizeof(batBuf), "BAT %lu.%02luV",
                     (unsigned long)(batteryMv / 1000), (unsigned long)((batteryMv % 1000) / 10));
            batCol = (batteryMv >= 3700) ? C_GREEN : (batteryMv >= 3450 ? C_AMBER : C_RED);
        }
        draw_text(96, 7, batBuf, batCol, 1);
    }
    draw_wifi_icon(250, 17, wifi_mgr_is_connected(), wifi_mgr_get_rssi());
    char hzBuf[16];
    snprintf(hzBuf, sizeof(hzBuf), "%2uHz", (unsigned)telemetry_frequency);
    uint16_t hzCol = (telemetry_frequency >= 10) ? C_GREEN : (telemetry_frequency > 0 ? C_AMBER : C_RED);
    draw_text(268, 4, hzBuf, hzCol, 2);

    bool tlmOk = !lostTelemetry;
    draw_badge(6, 22, 100, tlmOk ? "TLM OK" : "NO TLM", tlmOk);
    draw_badge(110, 22, 100, gotFix ? "GPS FIX" : "NO FIX", gotFix);
    draw_badge(214, 22, 100, homeSet ? "HOME OK" : "NO HOME", homeSet);

    int cx = 71, cy = 114, r = 52;
    draw_circle(cx, cy, r, C_BORDER);
    draw_circle(cx, cy, r - 18, 0x2104);
    draw_text(cx - 3, cy - r - 9, "N", C_GRAY, 1);
    draw_text(cx + r + 4, cy - 3, "E", C_GRAY, 1);
    draw_text(cx - 3, cy + r + 3, "S", C_GRAY, 1);
    draw_text(cx - r - 9, cy - 3, "W", C_GRAY, 1);

    int hdg10 = getHeading(); // tenths of a degree (0..3599)
    bool magValid = hud_has_mag() && hdg10 >= 0 && hdg10 < 3600;
    float hdgDeg = hdg10 * 0.1f;
    if (magValid) {
        float hdgRad = hdgDeg * 3.1415926f / 180.0f;
        draw_line(cx, cy, cx + (int)(sinf(hdgRad) * (r - 6)), cy - (int)(cosf(hdgRad) * (r - 6)), C_CYAN, 2);
    }

    float brgDeg = (targetPosition.heading % 3600) * 0.1f;
    float brgRad = brgDeg * 3.1415926f / 180.0f;
    draw_line(cx, cy, cx + (int)(sinf(brgRad) * (r - 3)), cy - (int)(cosf(brgRad) * (r - 3)), C_AMBER, 2);
    fill_rect(cx - 2, cy - 2, 5, 5, C_WHITE);

    char buf[32];
    if (magValid) snprintf(buf, sizeof(buf), "%3d", hdg10 / 10);
    else snprintf(buf, sizeof(buf), "NO MAG");
    draw_card(144, 44, 82, 44, "HDG", buf, magValid ? C_CYAN : C_RED);

    snprintf(buf, sizeof(buf), "%3u", (unsigned)((targetPosition.heading % 3600) / 10));
    draw_card(232, 44, 82, 44, "BRG", buf, C_AMBER);

    snprintf(buf, sizeof(buf), "%2d", (int)tiltTarget);
    draw_card(144, 93, 82, 44, "TILT", buf, C_GREEN);

    snprintf(buf, sizeof(buf), "%luM", (unsigned long)targetPosition.distance);
    draw_card(232, 93, 82, 44, "DIST", buf, C_WHITE);

    snprintf(buf, sizeof(buf), "%dM", (int)targetPosition.alt);
    draw_card(144, 142, 82, 44, "ALT", buf, C_WHITE);

    snprintf(buf, sizeof(buf), "%u", (unsigned)pwmPan);
    draw_card(232, 142, 82, 44, "PWM", buf, C_GRAY);

    draw_button(6, 192, 151, 42, "SET HOME", C_BORDER, homePressed, 1, 1);
    draw_button(163, 192, 151, 42, "MENU/CAL", C_BORDER, menuPressed, 2, 1);
}

static void render_menu_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    esp32_virtual_home_btn = 0;
    esp32_virtual_menu_btn = 0;

    draw_text(6, 6, "MENU / CALIBRATION", C_WHITE, 1);

    const char *banner = statusBanner;
    uint16_t bannerCol = C_CYAN;
    if (hud_is_calibrating_mag()) { banner = "CALIBRATING MAG..."; bannerCol = C_AMBER; }
    else if (hud_is_calibrating_pan()) { banner = "CALIBRATING PAN..."; bannerCol = C_AMBER; }
    else if ((int32_t)(millis() - bannerUntilMs) > 0) {
        snprintf(statusBanner, sizeof(statusBanner), "TLM: %s", get_proto_name(hud_get_protocol()));
        banner = statusBanner;
        bannerCol = C_GRAY;
    }
    fill_rect(6, 18, 308, 20, C_PANEL);
    draw_rect(6, 18, 308, 20, bannerCol);
    draw_text(12, 24, banner, bannerCol, 1);

    bool b1 = touched && hit(tx, ty, 6, 44, 151, 44);
    bool b2 = touched && hit(tx, ty, 163, 44, 151, 44);
    bool b3 = touched && hit(tx, ty, 6, 94, 151, 44);
    bool b4 = touched && hit(tx, ty, 163, 94, 151, 44);
    bool b5 = touched && hit(tx, ty, 6, 144, 151, 44);
    bool b6 = touched && hit(tx, ty, 163, 144, 151, 44);
    bool b7 = touched && hit(tx, ty, 6, 194, 151, 40);
    bool b8 = touched && hit(tx, ty, 163, 194, 151, 40);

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
            char msg[32];
            snprintf(msg, sizeof(msg), "PROTO: %s", protoList[nextIdx].name);
            set_banner(msg);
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
            set_banner("SAVED TO NVS");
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

    draw_button(6, 44, 151, 44, "CAL MAG", C_BORDER, b1, 11, 1);
    draw_button(163, 44, 151, 44, "CAL PAN0", C_BORDER, b2, 12, 1);

    char protoBtn[32];
    snprintf(protoBtn, sizeof(protoBtn), "PROTO: %s", get_proto_name(hud_get_protocol()));
    draw_button(6, 94, 151, 44, protoBtn, C_CYAN, b3, 13, 1);

    char wifiBtn[36];
    const char *wTarget = (wifi_mgr_get_target() == WIFI_TARGET_ELRS) ? "ELRS" : "MLRS";
    if (wifi_mgr_is_connected()) {
        snprintf(wifiBtn, sizeof(wifiBtn), "WIFI %s (%d)", wTarget, wifi_mgr_get_rssi());
    } else {
        snprintf(wifiBtn, sizeof(wifiBtn), "WIFI %s: ...", wTarget);
    }
    draw_button(163, 94, 151, 44, wifiBtn, wifi_mgr_is_connected() ? C_GREEN : C_AMBER, b4, 14, 1);

    draw_button(6, 144, 151, 44, "DIAG / SERVOS", C_BORDER, b5, 15, 1);
    draw_button(163, 144, 151, 44, "SAVE CONFIG", C_GREEN, b6, 16, 1);
    draw_button(6, 194, 151, 40, "BACK TO HUD", C_BORDER, b7, 17, 1);
    draw_button(163, 194, 151, 40, "SETTINGS", C_CYAN, b8, 18, 1);
}

static void draw_toggle(int x, int y, int w, int h, const char *name, bool on, bool pressed, uint8_t id)
{
    char lbl[32];
    snprintf(lbl, sizeof(lbl), "%s: %s", name, on ? "ON" : "OFF");
    draw_button(x, y, w, h, lbl, on ? C_GREEN : C_BORDER, pressed, id, 1);
}

static void render_cfg_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    esp32_virtual_home_btn = 0;
    esp32_virtual_menu_btn = 0;

    draw_text(6, 6, "SETTINGS", C_WHITE, 1);
    if ((int32_t)(millis() - bannerUntilMs) < 0) {
        draw_text(70, 6, statusBanner, C_CYAN, 1);
    }

    bool oMinus = touched && hit(tx, ty, 6, 20, 60, 38);
    bool oPlus  = touched && hit(tx, ty, 254, 20, 60, 38);
    bool baud   = touched && hit(tx, ty, 6, 62, 308, 34);
    bool tEas   = touched && hit(tx, ty, 6, 100, 151, 30);
    bool tEps   = touched && hit(tx, ty, 163, 100, 151, 30);
    bool tNop   = touched && hit(tx, ty, 6, 134, 151, 30);
    bool tAut   = touched && hit(tx, ty, 163, 134, 151, 30);
    bool tBat   = touched && hit(tx, ty, 6, 168, 151, 28);
    bool save   = touched && hit(tx, ty, 163, 168, 151, 28);
    bool back   = touched && hit(tx, ty, 6, 202, 308, 34);

    if (tap) {
        if (oMinus)      { trigger_flash(41); hud_offset_step(-1); }
        else if (oPlus)  { trigger_flash(42); hud_offset_step(1); }
        else if (baud)   { trigger_flash(43); hud_cycle_tlm_baud(); }
        else if (tEas)   { trigger_flash(44); hud_feature_toggle(HUD_FEAT_EASING); }
        else if (tEps)   { trigger_flash(45); hud_feature_toggle(HUD_FEAT_EPS); }
        else if (tNop)   { trigger_flash(46); hud_feature_toggle(HUD_FEAT_NOPID); }
        else if (tAut)   { trigger_flash(47); hud_feature_toggle(HUD_FEAT_AUTODETECT); }
        else if (tBat)   { trigger_flash(48); hud_feature_toggle(HUD_FEAT_VBAT); }
        else if (save)   { trigger_flash(49); hud_save_config(); set_banner("SAVED TO NVS"); }
        else if (back)   { trigger_flash(50); currentPage = PAGE_MENU; return; }
    }

    draw_button(6, 20, 60, 38, "OFF -", C_BORDER, oMinus, 41, 1);
    fill_rect(70, 20, 180, 38, C_PANEL);
    draw_rect(70, 20, 180, 38, C_BORDER);
    char buf[40];
    snprintf(buf, sizeof(buf), "OFFSET %d", (int)hud_get_offset());
    draw_text(70 + (180 - (int)strlen(buf) * 12) / 2, 26, buf, C_AMBER, 2);
    snprintf(buf, sizeof(buf), "efectivo %d (trim incl.)", (int)hud_get_effective_offset());
    draw_text(70 + (180 - (int)strlen(buf) * 6) / 2, 46, buf, C_GRAY, 1);
    draw_button(254, 20, 60, 38, "OFF +", C_BORDER, oPlus, 42, 1);

    snprintf(buf, sizeof(buf), "TLM BAUD (UART1): %lu", (unsigned long)hud_get_tlm_baud());
    draw_button(6, 62, 308, 34, buf, C_CYAN, baud, 43, 1);

    draw_toggle(6, 100, 151, 30, "EASING", hud_feature_enabled(HUD_FEAT_EASING), tEas, 44);
    draw_toggle(163, 100, 151, 30, "EPS", hud_feature_enabled(HUD_FEAT_EPS), tEps, 45);
    draw_toggle(6, 134, 151, 30, "NOPID", hud_feature_enabled(HUD_FEAT_NOPID), tNop, 46);
    draw_toggle(163, 134, 151, 30, "AUTODETECT", hud_feature_enabled(HUD_FEAT_AUTODETECT), tAut, 47);
    draw_toggle(6, 168, 151, 28, "VBAT", hud_feature_enabled(HUD_FEAT_VBAT), tBat, 48);
    draw_button(163, 168, 151, 28, "SAVE CONFIG", C_GREEN, save, 49, 1);

    draw_button(6, 202, 308, 34, "BACK TO MENU", C_BORDER, back, 50, 1);
}

static void render_diag_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    draw_text(6, 6, "DIAGNOSTICS & SERVOS", C_WHITE, 1);

    fill_rect(6, 22, 164, 164, C_PANEL);
    draw_rect(6, 22, 164, 164, C_BORDER);

    char line[48];
    snprintf(line, sizeof(line), "MAG: %s HDG:%d", hud_has_mag() ? "OK" : "NO", getHeading() / 10);
    draw_text(12, 30, line, hud_has_mag() ? C_GREEN : C_RED, 1);

    snprintf(line, sizeof(line), "I2C ERR:%u OFF:%d", (unsigned)i2cGetErrorCounter(), (int)hud_get_offset());
    draw_text(12, 52, line, C_GRAY, 1);

    snprintf(line, sizeof(line), "PAN:%u TILT:%u", (unsigned)pwmPan, (unsigned)pwmTilt);
    draw_text(12, 74, line, C_CYAN, 1);

    snprintf(line, sizeof(line), "TLM:%s FIX:%s HM:%s",
             !lostTelemetry ? "Y" : "N", gotFix ? "Y" : "N", homeSet ? "Y" : "N");
    draw_text(12, 96, line, C_AMBER, 1);

    snprintf(line, sizeof(line), "PROTO: %s (%uHz)", get_proto_name(hud_get_protocol()), (unsigned)telemetry_frequency);
    draw_text(12, 118, line, C_WHITE, 1);

    snprintf(line, sizeof(line), "PAN:15 TILT:16");
    draw_text(12, 140, line, C_GRAY, 1);

    snprintf(line, sizeof(line), "I2C:17/18 GPS:21");
    draw_text(12, 158, line, C_GRAY, 1);

    bool d1 = touched && hit(tx, ty, 176, 22, 66, 48);
    bool d2 = touched && hit(tx, ty, 248, 22, 66, 48);
    bool d3 = touched && hit(tx, ty, 176, 76, 66, 48);
    bool d4 = touched && hit(tx, ty, 248, 76, 66, 48);
    bool d5 = touched && hit(tx, ty, 176, 130, 138, 56);
    bool d6 = touched && hit(tx, ty, 6, 194, 308, 40);

    if (tap) {
        if (d1) { trigger_flash(21); pwmPan = (pwmPan > 1050) ? pwmPan - 50 : 1000; pwmWriteServo(0, pwmPan); }
        else if (d2) { trigger_flash(22); pwmPan = (pwmPan < 1950) ? pwmPan + 50 : 2000; pwmWriteServo(0, pwmPan); }
        else if (d3) { trigger_flash(23); pwmTilt = (pwmTilt > 1050) ? pwmTilt - 50 : 1000; pwmWriteServo(1, pwmTilt); }
        else if (d4) { trigger_flash(24); pwmTilt = (pwmTilt < 1950) ? pwmTilt + 50 : 2000; pwmWriteServo(1, pwmTilt); }
        else if (d5) { trigger_flash(25); pwmPan = 1500; pwmTilt = 1500; pwmWriteServo(0, 1500); pwmWriteServo(1, 1500); }
        else if (d6) { trigger_flash(26); currentPage = PAGE_MENU; return; }
    }

    draw_button(176, 22, 66, 48, "PAN-", C_BORDER, d1, 21, 1);
    draw_button(248, 22, 66, 48, "PAN+", C_BORDER, d2, 22, 1);
    draw_button(176, 76, 66, 48, "TILT-", C_BORDER, d3, 23, 1);
    draw_button(248, 76, 66, 48, "TILT+", C_BORDER, d4, 24, 1);
    draw_button(176, 130, 138, 56, "CENTER 1500", C_CYAN, d5, 25, 1);
    draw_button(6, 194, 308, 40, "BACK TO MENU", C_BORDER, d6, 26, 1);
}

static void render_wifi_page(bool touched, bool tap, uint16_t tx, uint16_t ty)
{
    draw_text(6, 6, "WIFI TELEMETRY", C_WHITE, 1);

    fill_rect(6, 22, 164, 164, C_PANEL);
    draw_rect(6, 22, 164, 164, C_BORDER);

    bool conn = wifi_mgr_is_connected();
    char ipBuf[24];
    wifi_mgr_get_ip(ipBuf, sizeof(ipBuf));

    char line[48];
    snprintf(line, sizeof(line), "ST: %s", conn ? "CONECTADO" : "BUSCANDO...");
    draw_text(12, 28, line, conn ? C_GREEN : C_AMBER, 1);

    snprintf(line, sizeof(line), "MODO: %s", (wifi_mgr_get_target() == WIFI_TARGET_ELRS) ? "ELRS" : "MLRS");
    draw_text(12, 44, line, C_CYAN, 1);

    snprintf(line, sizeof(line), "%.24s", wifi_mgr_get_target_ssid());
    draw_text(12, 60, line, C_WHITE, 1);

    snprintf(line, sizeof(line), "IP: %s", ipBuf);
    draw_text(12, 76, line, C_GRAY, 1);

    snprintf(line, sizeof(line), "RSSI: %d dBm", wifi_mgr_get_rssi());
    draw_text(12, 92, line, C_AMBER, 1);

    snprintf(line, sizeof(line), "PKTS: %lu", (unsigned long)wifi_mgr_get_udp_packets());
    draw_text(12, 108, line, C_AMBER, 1);

    int apc = wifi_mgr_get_ap_clients();
    snprintf(line, sizeof(line), "AP %s", wifi_mgr_get_ap_ssid());
    draw_text(12, 132, line, apc >= 0 ? C_GREEN : C_RED, 1);
    snprintf(line, sizeof(line), "CLIENTES AP: %d", apc < 0 ? 0 : apc);
    draw_text(12, 148, line, C_GRAY, 1);
    snprintf(line, sizeof(line), "FWD UDP %u: %lu", (unsigned)wifi_mgr_get_fwd_port(), (unsigned long)wifi_mgr_get_fwd_packets());
    draw_text(12, 164, line, C_CYAN, 1);

    bool w1 = touched && hit(tx, ty, 176, 22, 138, 50);
    bool w2 = touched && hit(tx, ty, 176, 78, 138, 50);
    bool w3 = touched && hit(tx, ty, 176, 134, 138, 52);
    bool w4 = touched && hit(tx, ty, 6, 194, 308, 40);

    if (tap) {
        if (w1) { trigger_flash(31); wifi_mgr_set_target(WIFI_TARGET_ELRS); }
        else if (w2) { trigger_flash(32); wifi_mgr_set_target(WIFI_TARGET_MLRS); }
        else if (w3) { trigger_flash(33); wifi_mgr_reconnect(); }
        else if (w4) { trigger_flash(34); currentPage = PAGE_MENU; return; }
    }

    draw_button(176, 22, 138, 50, "USAR ELRS", (wifi_mgr_get_target() == WIFI_TARGET_ELRS) ? C_CYAN : C_BORDER, w1, 31, 1);
    draw_button(176, 78, 138, 50, "USAR MLRS", (wifi_mgr_get_target() == WIFI_TARGET_MLRS) ? C_CYAN : C_BORDER, w2, 32, 1);
    draw_button(176, 134, 138, 52, "RECONECTAR", C_AMBER, w3, 33, 1);
    draw_button(6, 194, 308, 40, "BACK TO MENU", C_BORDER, w4, 34, 1);
}

void hud_update(void)
{
    if (!fb) return;

    uint16_t tx = 0, ty = 0;
    bool touched = thmi_get_touch(&tx, &ty);
    bool tap = touched && !wasTouched;
    wasTouched = touched;

    fill_rect(0, 0, HUD_W, HUD_H, C_BG);

    switch (currentPage) {
        case PAGE_HUD:  render_hud_page(touched, tap, tx, ty); break;
        case PAGE_MENU: render_menu_page(touched, tap, tx, ty); break;
        case PAGE_DIAG: render_diag_page(touched, tap, tx, ty); break;
        case PAGE_WIFI: render_wifi_page(touched, tap, tx, ty); break;
        case PAGE_CFG:  render_cfg_page(touched, tap, tx, ty); break;
    }

    thmi_push_framebuffer(fb);
}
