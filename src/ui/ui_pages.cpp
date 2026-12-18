// Paginas secundarias de la UI LVGL 9.6.1 para LilyGO T-HMI (320x240):
// MENU, SETTINGS (CFG), DIAG, WIFI, WIFI_SCAN y WIFI_PASS (teclado QWERTY).
#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <lvgl.h>

#include "ui_internal.h"
#include "wifi_manager.h"
#include "audio_ui.h"

extern "C" {
#include "platform.h"
#include "tracker/defines.h"
#include "config/runtime_config.h"
#include "config/config.h"

extern uint16_t pwmPan;
extern uint16_t pwmTilt;
extern void pwmWriteServo(uint8_t index, uint16_t value);
extern uint16_t i2cGetErrorCounter(void);
extern int i2cGetLastError(void);

uint16_t hud_get_protocol(void);
void hud_set_protocol(uint16_t proto);
void hud_start_cal_mag(void);
void hud_start_cal_pan(void);
bool hud_is_calibrating_mag(void);
bool hud_is_calibrating_pan(void);
bool hud_has_mag(void);
int16_t hud_get_offset(void);
void hud_set_offset(int16_t off);
void hud_offset_step(int16_t delta);
int16_t hud_get_effective_offset(void);
uint32_t hud_get_tlm_baud(void);
uint32_t hud_cycle_tlm_baud(void);
bool hud_feature_enabled(uint32_t mask);
void hud_feature_toggle(uint32_t mask);
void hud_save_config(void);
}

typedef struct {
    uint16_t proto;
    const char *name;
} proto_entry_t;

static const proto_entry_t protoList[] = {
    { TP_MAVLINK,   "MAVLINK" },
    { TP_CROSSFIRE, "CRSF" },
    { TP_LTM,       "LTM" },
    { TP_FRSKY_D,   "FRSKY D" },
    { TP_FRSKY_X,   "FRSKY X" },
    { TP_MFD,       "MFD" },
    { TP_GPS_TELEMETRY, "GPS TLM" },
    { TP_PITLAB,    "PITLAB" },
    { TP_RVOSD,     "RVOSD" }
};

static const char *get_proto_name(uint16_t proto)
{
    for (size_t i = 0; i < sizeof(protoList) / sizeof(protoList[0]); i++) {
        if (protoList[i].proto == proto) return protoList[i].name;
    }
    return "OTHER";
}

static void ui_label_set_if_changed(lv_obj_t *label, const char *txt)
{
    if (!label) return;
    if (strcmp(lv_label_get_text(label), txt) != 0) {
        lv_label_set_text(label, txt);
    }
}

static lv_obj_t *make_panel(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *p = lv_obj_create(parent);
    lv_obj_set_size(p, w, h);
    lv_obj_set_pos(p, x, y);
    lv_obj_set_style_bg_color(p, C565(C_PANEL), LV_PART_MAIN);
    lv_obj_set_style_border_color(p, C565(C_BORDER), LV_PART_MAIN);
    lv_obj_set_style_border_width(p, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(p, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(p, 0, LV_PART_MAIN);
    lv_obj_remove_flag(p, LV_OBJ_FLAG_SCROLLABLE);
    return p;
}

// ===========================================================================
// 1. MENU / CAL
// ===========================================================================
static lv_obj_t *menuBannerBox = nullptr;
static lv_obj_t *menuBannerLabel = nullptr;
static lv_obj_t *menuBtnCalMag = nullptr;
static lv_obj_t *menuBtnCalPan = nullptr;
static lv_obj_t *menuBtnProto = nullptr;
static lv_obj_t *menuBtnWifi = nullptr;
static lv_obj_t *menuBtnDiag = nullptr;
static lv_obj_t *menuBtnSettings = nullptr;
static lv_obj_t *menuBtnSave = nullptr;
static lv_obj_t *menuBtnBack = nullptr;

static void menu_cal_mag_cb(lv_event_t *e)
{
    (void)e;
    hud_start_cal_mag();
    ui_set_banner("CAL MAG...");
    ui_flash_button(menuBtnCalMag, C565(C_AMBER), false);
}

static void menu_cal_pan_cb(lv_event_t *e)
{
    (void)e;
    hud_start_cal_pan();
    ui_set_banner("CAL PAN...");
    ui_flash_button(menuBtnCalPan, C565(C_AMBER), false);
}

static void menu_proto_cb(lv_event_t *e)
{
    (void)e;
    uint16_t cur = hud_get_protocol();
    size_t n = sizeof(protoList) / sizeof(protoList[0]);
    size_t idx = 0;
    for (size_t i = 0; i < n; i++) {
        if (protoList[i].proto == cur) { idx = (i + 1) % n; break; }
    }
    hud_set_protocol(protoList[idx].proto);
    char msg[32];
    snprintf(msg, sizeof(msg), "PROTO: %s", protoList[idx].name);
    ui_set_banner(msg);
    ui_flash_button(menuBtnProto, C565(C_CYAN), false);
}

static void menu_wifi_cb(lv_event_t *e)
{
    (void)e;
    ui_flash_button(menuBtnWifi, wifi_mgr_is_connected() ? C565(C_GREEN) : C565(C_AMBER), false);
    ui_goto_page(PAGE_WIFI);
}

static void menu_diag_cb(lv_event_t *e)
{
    (void)e;
    ui_flash_button(menuBtnDiag, C565(C_BORDER), false);
    ui_goto_page(PAGE_DIAG);
}

static void menu_settings_cb(lv_event_t *e)
{
    (void)e;
    ui_flash_button(menuBtnSettings, C565(C_CYAN), false);
    ui_goto_page(PAGE_CFG);
}

static void menu_save_cb(lv_event_t *e)
{
    (void)e;
    hud_save_config();
    ui_set_banner("GUARDADO NVS");
    ui_flash_button(menuBtnSave, C565(C_GREEN), true);
}

static void menu_back_cb(lv_event_t *e)
{
    (void)e;
    ui_flash_button(menuBtnBack, C565(C_BORDER), false);
    ui_goto_page(PAGE_HUD);
}

void ui_build_menu_page(void)
{
    lv_obj_t *scr = lv_obj_create(nullptr);
    ui_style_screen(scr);
    ui_screens[PAGE_MENU] = scr;

    lv_obj_t *hdr = lv_label_create(scr);
    lv_label_set_text(hdr, "MENU / CAL");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(hdr, 8, 5);

    menuBannerBox = make_panel(scr, 114, 2, 200, 22);
    menuBannerLabel = lv_label_create(menuBannerBox);
    lv_label_set_text(menuBannerLabel, "READY");
    lv_obj_set_style_text_font(menuBannerLabel, &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_color(menuBannerLabel, C565(C_CYAN), LV_PART_MAIN);
    lv_obj_center(menuBannerLabel);

    menuBtnCalMag   = ui_make_button(scr, "CAL MAG",   6,  30, 150, 46, C565(C_AMBER),  menu_cal_mag_cb, nullptr);
    menuBtnCalPan   = ui_make_button(scr, "CAL PAN", 164,  30, 150, 46, C565(C_AMBER),  menu_cal_pan_cb, nullptr);
    menuBtnProto    = ui_make_button(scr, "PROTO",     6,  82, 150, 46, C565(C_CYAN),   menu_proto_cb, nullptr);
    menuBtnWifi     = ui_make_button(scr, "WIFI",    164,  82, 150, 46, C565(C_AMBER),  menu_wifi_cb, nullptr);
    menuBtnDiag     = ui_make_button(scr, "DIAG",      6, 134, 150, 46, C565(C_BORDER), menu_diag_cb, nullptr);
    menuBtnSettings = ui_make_button(scr, "SETTINGS",164, 134, 150, 46, C565(C_CYAN),   menu_settings_cb, nullptr);
    menuBtnSave     = ui_make_button(scr, "SAVE NVS",  6, 186, 150, 46, C565(C_GREEN),  menu_save_cb, nullptr);
    menuBtnBack     = ui_make_button(scr, "< HUD",   164, 186, 150, 46, C565(C_BORDER), menu_back_cb, nullptr);
}

void ui_update_menu_page(void)
{
    if (ui_current_page != PAGE_MENU) return;

    const char *banner = ui_banner_active() ? ui_banner_msg() : "READY";
    ui_label_set_if_changed(menuBannerLabel, banner);

    bool calM = hud_is_calibrating_mag();
    bool calP = hud_is_calibrating_pan();
    ui_label_set_if_changed(ui_button_label(menuBtnCalMag), calM ? "CAL MAG..." : "CAL MAG");
    ui_label_set_if_changed(ui_button_label(menuBtnCalPan), calP ? "CAL PAN..." : "CAL PAN");
    ui_button_set_accent(menuBtnCalMag, calM ? C565(C_GREEN) : C565(C_AMBER));
    ui_button_set_accent(menuBtnCalPan, calP ? C565(C_GREEN) : C565(C_AMBER));

    char buf[36];
    snprintf(buf, sizeof(buf), "PROTO: %s", get_proto_name(hud_get_protocol()));
    ui_label_set_if_changed(ui_button_label(menuBtnProto), buf);

    wifi_target_t wt = wifi_mgr_get_target();
    const char *wName = (wt == WIFI_TARGET_ELRS) ? "ELRS" : (wt == WIFI_TARGET_MLRS ? "mLRS" : "CUST");
    if (wifi_mgr_is_connected()) {
        snprintf(buf, sizeof(buf), "WIFI %s %ddB", wName, wifi_mgr_get_rssi());
    } else {
        snprintf(buf, sizeof(buf), "WIFI %s (---)", wName);
    }
    ui_label_set_if_changed(ui_button_label(menuBtnWifi), buf);
    ui_button_set_accent(menuBtnWifi, wifi_mgr_is_connected() ? C565(C_GREEN) : C565(C_AMBER));
}

// ===========================================================================
// 2. SETTINGS (CFG)
// ===========================================================================
static lv_obj_t *cfgBannerLabel = nullptr;
static lv_obj_t *cfgOffMinus = nullptr;
static lv_obj_t *cfgOffPlus = nullptr;
static lv_obj_t *cfgOffVal = nullptr;
static lv_obj_t *cfgBtnBaud = nullptr;
static lv_obj_t *cfgTgEasing = nullptr;
static lv_obj_t *cfgTgEps = nullptr;
static lv_obj_t *cfgTgNopid = nullptr;
static lv_obj_t *cfgTgAuto = nullptr;
static lv_obj_t *cfgBtnAp = nullptr;
static lv_obj_t *cfgBtnTx = nullptr;
static lv_obj_t *cfgBtnFlip = nullptr;
static lv_obj_t *cfgLblInfo1 = nullptr;
static lv_obj_t *cfgLblInfo2 = nullptr;
static lv_obj_t *cfgBtnBack = nullptr;
static lv_obj_t *cfgBtnSave = nullptr;

static void cfg_off_m_cb(lv_event_t *e) { (void)e; hud_offset_step(-1); ui_flash_button(cfgOffMinus, C565(C_BORDER), false); }
static void cfg_off_p_cb(lv_event_t *e) { (void)e; hud_offset_step(+1); ui_flash_button(cfgOffPlus, C565(C_BORDER), false); }
static void cfg_baud_cb(lv_event_t *e) { (void)e; hud_cycle_tlm_baud(); ui_flash_button(cfgBtnBaud, C565(C_CYAN), false); }
static void cfg_easing_cb(lv_event_t *e) { (void)e; hud_feature_toggle(FEATURE_EASING); ui_flash_button(cfgTgEasing, C565(C_CYAN), false); }
static void cfg_eps_cb(lv_event_t *e) { (void)e; hud_feature_toggle(FEATURE_EPS); ui_flash_button(cfgTgEps, C565(C_CYAN), false); }
static void cfg_nopid_cb(lv_event_t *e) { (void)e; hud_feature_toggle(FEATURE_NOPID); ui_flash_button(cfgTgNopid, C565(C_CYAN), false); }
static void cfg_auto_cb(lv_event_t *e) { (void)e; hud_feature_toggle(FEATURE_AUTODETECT); ui_flash_button(cfgTgAuto, C565(C_CYAN), false); }
static void cfg_ap_cb(lv_event_t *e) { (void)e; wifi_mgr_set_ap_enabled(!wifi_mgr_get_ap_enabled()); ui_flash_button(cfgBtnAp, C565(C_GREEN), false); }
static void cfg_tx_cb(lv_event_t *e) { (void)e; wifi_mgr_cycle_txpower(); ui_flash_button(cfgBtnTx, C565(C_CYAN), false); }
static void cfg_flip_cb(lv_event_t *e) { (void)e; ui_set_flip180(!ui_get_flip180()); ui_flash_button(cfgBtnFlip, C565(C_AMBER), false); }
static void cfg_save_cb(lv_event_t *e) { (void)e; hud_save_config(); ui_set_banner("SAVED"); ui_flash_button(cfgBtnSave, C565(C_GREEN), false); }
static void cfg_back_cb(lv_event_t *e) { (void)e; ui_flash_button(cfgBtnBack, C565(C_BORDER), false); ui_goto_page(PAGE_MENU); }

void ui_build_cfg_page(void)
{
    lv_obj_t *scr = lv_obj_create(nullptr);
    ui_style_screen(scr);
    ui_screens[PAGE_CFG] = scr;

    lv_obj_t *hdr = lv_label_create(scr);
    lv_label_set_text(hdr, "SETTINGS");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(hdr, 6, 4);

    cfgBannerLabel = lv_label_create(scr);
    lv_label_set_text(cfgBannerLabel, "");
    lv_obj_set_style_text_font(cfgBannerLabel, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(cfgBannerLabel, C565(C_GREEN), LV_PART_MAIN);
    lv_obj_set_pos(cfgBannerLabel, 110, 5);

    // Row 1: Offset + Baud (y=24, h=38)
    cfgOffMinus = ui_make_button(scr, "OFF -", 6, 24, 46, 38, C565(C_BORDER), cfg_off_m_cb, nullptr);
    lv_obj_t *offBox = make_panel(scr, 54, 24, 72, 38);
    cfgOffVal = lv_label_create(offBox);
    lv_label_set_text(cfgOffVal, "0 / 0");
    lv_obj_set_style_text_font(cfgOffVal, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_center(cfgOffVal);
    cfgOffPlus  = ui_make_button(scr, "OFF +", 128, 24, 46, 38, C565(C_BORDER), cfg_off_p_cb, nullptr);
    cfgBtnBaud  = ui_make_button(scr, "BAUD 57600", 178, 24, 136, 38, C565(C_CYAN), cfg_baud_cb, nullptr);

    // Row 2: 4 toggles (y=66, h=36)
    cfgTgEasing = ui_make_button(scr, "EASING",   6, 66, 74, 36, C565(C_BORDER), cfg_easing_cb, nullptr);
    cfgTgEps    = ui_make_button(scr, "EPS",     84, 66, 74, 36, C565(C_BORDER), cfg_eps_cb, nullptr);
    cfgTgNopid  = ui_make_button(scr, "NOPID",  162, 66, 74, 36, C565(C_BORDER), cfg_nopid_cb, nullptr);
    cfgTgAuto   = ui_make_button(scr, "AUTO",   240, 66, 74, 36, C565(C_BORDER), cfg_auto_cb, nullptr);
    lv_obj_set_style_text_font(ui_button_label(cfgTgEasing), &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_button_label(cfgTgEps),    &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_button_label(cfgTgNopid),  &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_button_label(cfgTgAuto),   &lv_font_montserrat_10, LV_PART_MAIN);

    // Row 3: AP / TX / ROTAR 180 (y=106, h=36)
    cfgBtnAp   = ui_make_button(scr, "AP ON",      6, 106, 100, 36, C565(C_GREEN),  cfg_ap_cb, nullptr);
    cfgBtnTx   = ui_make_button(scr, "TX 20dBm", 110, 106, 100, 36, C565(C_CYAN),   cfg_tx_cb, nullptr);
    cfgBtnFlip = ui_make_button(scr, "ROTAR 180",214, 106, 100, 36, C565(C_AMBER),  cfg_flip_cb, nullptr);
    lv_obj_set_style_text_font(ui_button_label(cfgBtnAp),   &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_button_label(cfgBtnTx),   &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_button_label(cfgBtnFlip), &lv_font_montserrat_10, LV_PART_MAIN);

    // Row 4: Info panel (y=146, h=44)
    lv_obj_t *infoBox = make_panel(scr, 6, 146, 308, 44);
    cfgLblInfo1 = lv_label_create(infoBox);
    lv_label_set_text(cfgLblInfo1, "AP: u360gts-THMI (0 cli)");
    lv_obj_set_style_text_font(cfgLblInfo1, &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_color(cfgLblInfo1, C565(C_GRAY), LV_PART_MAIN);
    lv_obj_set_pos(cfgLblInfo1, 6, 6);

    cfgLblInfo2 = lv_label_create(infoBox);
    lv_label_set_text(cfgLblInfo2, "UDP 14555: 0 pkts | Drops: 0");
    lv_obj_set_style_text_font(cfgLblInfo2, &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_color(cfgLblInfo2, C565(C_GRAY), LV_PART_MAIN);
    lv_obj_set_pos(cfgLblInfo2, 6, 24);

    // Row 5: Back / Save (y=196, h=38)
    cfgBtnBack = ui_make_button(scr, "< MENU",   6, 196, 150, 38, C565(C_BORDER), cfg_back_cb, nullptr);
    cfgBtnSave = ui_make_button(scr, "SAVE NVS",164, 196, 150, 38, C565(C_GREEN),  cfg_save_cb, nullptr);
}

static void cfg_refresh_toggle(lv_obj_t *btn, const char *name, uint32_t mask)
{
    bool on = hud_feature_enabled(mask);
    char b[20];
    snprintf(b, sizeof(b), "%s:%s", name, on ? "ON" : "OFF");
    ui_label_set_if_changed(ui_button_label(btn), b);
    ui_button_set_accent(btn, on ? C565(C_GREEN) : C565(C_BORDER));
}

void ui_update_cfg_page(void)
{
    if (ui_current_page != PAGE_CFG) return;

    ui_label_set_if_changed(cfgBannerLabel, ui_banner_active() ? ui_banner_msg() : "");

    char buf[64];
    snprintf(buf, sizeof(buf), "%d/%d", (int)hud_get_offset(), (int)hud_get_effective_offset());
    ui_label_set_if_changed(cfgOffVal, buf);

    snprintf(buf, sizeof(buf), "BAUD %lu", (unsigned long)hud_get_tlm_baud());
    ui_label_set_if_changed(ui_button_label(cfgBtnBaud), buf);

    cfg_refresh_toggle(cfgTgEasing, "EAS", FEATURE_EASING);
    cfg_refresh_toggle(cfgTgEps,    "EPS", FEATURE_EPS);
    cfg_refresh_toggle(cfgTgNopid,  "NPD", FEATURE_NOPID);
    cfg_refresh_toggle(cfgTgAuto,   "AUT", FEATURE_AUTODETECT);

    bool apOn = wifi_mgr_get_ap_enabled();
    ui_label_set_if_changed(ui_button_label(cfgBtnAp), apOn ? "AP: ON" : "AP: OFF");
    ui_button_set_accent(cfgBtnAp, apOn ? C565(C_GREEN) : C565(C_BORDER));

    snprintf(buf, sizeof(buf), "TX %.1fdBm", (double)wifi_mgr_get_txpower_dbm());
    ui_label_set_if_changed(ui_button_label(cfgBtnTx), buf);

    int apc = wifi_mgr_get_ap_clients();
    snprintf(buf, sizeof(buf), "AP: %s (%d cli)", wifi_mgr_get_ap_ssid(), apc < 0 ? 0 : apc);
    ui_label_set_if_changed(cfgLblInfo1, buf);

    snprintf(buf, sizeof(buf), "UDP %u: %lu pkts | Drops:%lu (r=%u)",
             (unsigned)wifi_mgr_get_fwd_port(),
             (unsigned long)wifi_mgr_get_fwd_packets(),
             (unsigned long)wifi_mgr_get_sta_drops(),
             (unsigned)wifi_mgr_get_sta_last_reason());
    ui_label_set_if_changed(cfgLblInfo2, buf);
}

// ===========================================================================
// 3. DIAGNOSTICS
// ===========================================================================
static lv_obj_t *diagLbl1 = nullptr;
static lv_obj_t *diagLbl2 = nullptr;
static lv_obj_t *diagLbl3 = nullptr;
static lv_obj_t *diagBtnOm = nullptr;
static lv_obj_t *diagBtnOp = nullptr;
static lv_obj_t *diagBtnBack = nullptr;
static lv_obj_t *diagBtnP1 = nullptr, *diagBtnP2 = nullptr, *diagBtnP3 = nullptr;
static lv_obj_t *diagBtnT1 = nullptr, *diagBtnT2 = nullptr, *diagBtnT3 = nullptr;

static void diag_om_cb(lv_event_t *e) { (void)e; hud_offset_step(-10); ui_flash_button(diagBtnOm, C565(C_BORDER), false); }
static void diag_op_cb(lv_event_t *e) { (void)e; hud_offset_step(+10); ui_flash_button(diagBtnOp, C565(C_BORDER), false); }
static void diag_back_cb(lv_event_t *e) { (void)e; ui_flash_button(diagBtnBack, C565(C_BORDER), false); ui_goto_page(PAGE_MENU); }
static void diag_p1_cb(lv_event_t *e) { (void)e; pwmPan = 1000; pwmWriteServo(0, 1000); ui_flash_button(diagBtnP1, C565(C_CYAN), false); }
static void diag_p2_cb(lv_event_t *e) { (void)e; pwmPan = 1500; pwmWriteServo(0, 1500); ui_flash_button(diagBtnP2, C565(C_CYAN), false); }
static void diag_p3_cb(lv_event_t *e) { (void)e; pwmPan = 2000; pwmWriteServo(0, 2000); ui_flash_button(diagBtnP3, C565(C_CYAN), false); }
static void diag_t1_cb(lv_event_t *e) { (void)e; pwmTilt = 1000; pwmWriteServo(1, 1000); ui_flash_button(diagBtnT1, C565(C_AMBER), false); }
static void diag_t2_cb(lv_event_t *e) { (void)e; pwmTilt = 1500; pwmWriteServo(1, 1500); ui_flash_button(diagBtnT2, C565(C_AMBER), false); }
static void diag_t3_cb(lv_event_t *e) { (void)e; pwmTilt = 2000; pwmWriteServo(1, 2000); ui_flash_button(diagBtnT3, C565(C_AMBER), false); }

void ui_build_diag_page(void)
{
    lv_obj_t *scr = lv_obj_create(nullptr);
    ui_style_screen(scr);
    ui_screens[PAGE_DIAG] = scr;

    lv_obj_t *hdr = lv_label_create(scr);
    lv_label_set_text(hdr, "DIAGNOSTICS");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(hdr, 6, 4);

    lv_obj_t *box = make_panel(scr, 6, 24, 308, 62);
    diagLbl1 = lv_label_create(box);
    lv_obj_set_style_text_font(diagLbl1, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_pos(diagLbl1, 6, 4);
    diagLbl2 = lv_label_create(box);
    lv_obj_set_style_text_font(diagLbl2, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_pos(diagLbl2, 6, 23);
    diagLbl3 = lv_label_create(box);
    lv_obj_set_style_text_font(diagLbl3, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_pos(diagLbl3, 6, 42);

    diagBtnOm   = ui_make_button(scr, "OFF -10",   6, 92,  74, 32, C565(C_BORDER), diag_om_cb, nullptr);
    diagBtnOp   = ui_make_button(scr, "OFF +10",  84, 92,  74, 32, C565(C_BORDER), diag_op_cb, nullptr);
    diagBtnBack = ui_make_button(scr, "< MENU",  164, 92, 150, 32, C565(C_BORDER), diag_back_cb, nullptr);

    diagBtnP1 = ui_make_button(scr, "PAN 1000",   6, 130, 100, 48, C565(C_CYAN),  diag_p1_cb, nullptr);
    diagBtnP2 = ui_make_button(scr, "PAN 1500", 110, 130, 100, 48, C565(C_CYAN),  diag_p2_cb, nullptr);
    diagBtnP3 = ui_make_button(scr, "PAN 2000", 214, 130, 100, 48, C565(C_CYAN),  diag_p3_cb, nullptr);

    diagBtnT1 = ui_make_button(scr, "TILT 1000",  6, 184, 100, 48, C565(C_AMBER), diag_t1_cb, nullptr);
    diagBtnT2 = ui_make_button(scr, "TILT 1500",110, 184, 100, 48, C565(C_AMBER), diag_t2_cb, nullptr);
    diagBtnT3 = ui_make_button(scr, "TILT 2000",214, 184, 100, 48, C565(C_AMBER), diag_t3_cb, nullptr);
}

void ui_update_diag_page(void)
{
    if (ui_current_page != PAGE_DIAG) return;
    char buf[64];
    snprintf(buf, sizeof(buf), "MAG: %s | I2C Err: %u (last %d)",
             hud_has_mag() ? "RM3100" : "NONE",
             (unsigned)i2cGetErrorCounter(), i2cGetLastError());
    ui_label_set_if_changed(diagLbl1, buf);

    snprintf(buf, sizeof(buf), "BATT: %.2fV | OFF: %d (ef %d)",
             (double)(ui_get_battery_mv() * 0.001f),
             (int)hud_get_offset(), (int)hud_get_effective_offset());
    ui_label_set_if_changed(diagLbl2, buf);

    snprintf(buf, sizeof(buf), "PWM PAN: %u | TILT: %u",
             (unsigned)pwmPan, (unsigned)pwmTilt);
    ui_label_set_if_changed(diagLbl3, buf);
}

// ===========================================================================
// 4. WIFI / TELEMETRY LINK
// ===========================================================================
static lv_obj_t *wifiLblEstado = nullptr;
static lv_obj_t *wifiLblModo = nullptr;
static lv_obj_t *wifiLblSsid = nullptr;
static lv_obj_t *wifiLblIp = nullptr;
static lv_obj_t *wifiLblRssiUdp = nullptr;
static lv_obj_t *wifiBtnElrs = nullptr;
static lv_obj_t *wifiBtnMlrs = nullptr;
static lv_obj_t *wifiBtnScan = nullptr;
static lv_obj_t *wifiBtnReconn = nullptr;
static lv_obj_t *wifiBtnBack = nullptr;

static void wifi_elrs_cb(lv_event_t *e) { (void)e; wifi_mgr_set_target(WIFI_TARGET_ELRS); ui_flash_button(wifiBtnElrs, C565(C_GREEN), false); }
static void wifi_mlrs_cb(lv_event_t *e) { (void)e; wifi_mgr_set_target(WIFI_TARGET_MLRS); ui_flash_button(wifiBtnMlrs, C565(C_GREEN), false); }
static void wifi_scan_cb(lv_event_t *e) { (void)e; wifi_mgr_start_scan(); ui_flash_button(wifiBtnScan, C565(C_CYAN), false); ui_goto_page(PAGE_WIFI_SCAN); }
static void wifi_reconn_cb(lv_event_t *e) { (void)e; wifi_mgr_reconnect(); ui_flash_button(wifiBtnReconn, C565(C_CYAN), false); }
static void wifi_back_cb(lv_event_t *e) { (void)e; ui_flash_button(wifiBtnBack, C565(C_BORDER), false); ui_goto_page(PAGE_MENU); }

void ui_build_wifi_page(void)
{
    lv_obj_t *scr = lv_obj_create(nullptr);
    ui_style_screen(scr);
    ui_screens[PAGE_WIFI] = scr;

    lv_obj_t *hdr = lv_label_create(scr);
    lv_label_set_text(hdr, "WIFI / TELEMETRY");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(hdr, 6, 4);

    lv_obj_t *box = make_panel(scr, 6, 24, 308, 102);
    wifiLblEstado  = lv_label_create(box); lv_obj_set_pos(wifiLblEstado,  6,  4);
    wifiLblModo    = lv_label_create(box); lv_obj_set_pos(wifiLblModo,    6, 22);
    wifiLblSsid    = lv_label_create(box); lv_obj_set_pos(wifiLblSsid,    6, 40);
    wifiLblIp      = lv_label_create(box); lv_obj_set_pos(wifiLblIp,      6, 58);
    wifiLblRssiUdp = lv_label_create(box); lv_obj_set_pos(wifiLblRssiUdp, 6, 76);

    wifiBtnElrs   = ui_make_button(scr, "ELRS",        6, 132, 100, 46, C565(C_BORDER), wifi_elrs_cb, nullptr);
    wifiBtnMlrs   = ui_make_button(scr, "mLRS",      110, 132, 100, 46, C565(C_BORDER), wifi_mlrs_cb, nullptr);
    wifiBtnScan   = ui_make_button(scr, "ESCANEAR",  214, 132, 100, 46, C565(C_CYAN),   wifi_scan_cb, nullptr);
    wifiBtnReconn = ui_make_button(scr, "RECONECTAR",  6, 184, 150, 48, C565(C_CYAN),   wifi_reconn_cb, nullptr);
    wifiBtnBack   = ui_make_button(scr, "< MENU",    164, 184, 150, 48, C565(C_BORDER), wifi_back_cb, nullptr);
}

void ui_update_wifi_page(void)
{
    if (ui_current_page != PAGE_WIFI) return;
    bool conn = wifi_mgr_is_connected();
    wifi_target_t wt = wifi_mgr_get_target();

    ui_label_set_if_changed(wifiLblEstado, conn ? "Estado: CONECTADO" : "Estado: BUSCANDO...");
    lv_obj_set_style_text_color(wifiLblEstado, conn ? C565(C_GREEN) : C565(C_AMBER), LV_PART_MAIN);

    const char *mStr = (wt == WIFI_TARGET_ELRS) ? "Modo: ELRS (UDP 5005)"
                     : (wt == WIFI_TARGET_MLRS ? "Modo: mLRS (UDP 14550)"
                                               : "Modo: CUSTOM (UDP 5005/14550)");
    ui_label_set_if_changed(wifiLblModo, mStr);

    char line[64], ipBuf[24];
    snprintf(line, sizeof(line), "SSID: %.28s", wifi_mgr_get_target_ssid());
    ui_label_set_if_changed(wifiLblSsid, line);

    wifi_mgr_get_ip(ipBuf, sizeof(ipBuf));
    snprintf(line, sizeof(line), "IP: %s", ipBuf);
    ui_label_set_if_changed(wifiLblIp, line);

    snprintf(line, sizeof(line), "RSSI: %d dBm | UDP: %lu pkts",
             wifi_mgr_get_rssi(), (unsigned long)wifi_mgr_get_udp_packets());
    ui_label_set_if_changed(wifiLblRssiUdp, line);

    ui_button_set_accent(wifiBtnElrs, wt == WIFI_TARGET_ELRS ? C565(C_GREEN) : C565(C_BORDER));
    ui_button_set_accent(wifiBtnMlrs, wt == WIFI_TARGET_MLRS ? C565(C_GREEN) : C565(C_BORDER));
    ui_button_set_accent(wifiBtnScan, wt == WIFI_TARGET_CUSTOM ? C565(C_GREEN) : C565(C_CYAN));
}

// ===========================================================================
// 5. WIFI SCAN + 6. WIFI PASS (QWERTY)
// ===========================================================================
static char wifiSelectedSsid[33] = "";
static char wifiPassBuf[65] = "";
static bool kbdShift = false;
static bool kbdSym = false;

static lv_obj_t *scanStatus = nullptr;
static lv_obj_t *scanEmptyMsg = nullptr;
static lv_obj_t *scanCards[WIFI_SCAN_MAX] = {nullptr};
static lv_obj_t *scanCardName[WIFI_SCAN_MAX] = {nullptr};
static lv_obj_t *scanCardMeta[WIFI_SCAN_MAX] = {nullptr};
static lv_obj_t *scanBtnBack = nullptr;
static lv_obj_t *scanBtnRescan = nullptr;

static void pass_refresh_keyboard(void);

static void scan_item_cb(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    wifi_scan_item_t item;
    if (!wifi_mgr_get_scan_item(idx, &item)) return;
    snprintf(wifiSelectedSsid, sizeof(wifiSelectedSsid), "%s", item.ssid);
    wifiPassBuf[0] = '\0';
    kbdShift = false;
    kbdSym = false;
    audio_play_tap();
    if (item.open) {
        wifi_mgr_connect_custom(wifiSelectedSsid, "");
        ui_goto_page(PAGE_WIFI);
    } else {
        pass_refresh_keyboard();
        ui_goto_page(PAGE_WIFI_PASS);
    }
}

static void scan_back_cb(lv_event_t *e) { (void)e; ui_flash_button(scanBtnBack, C565(C_BORDER), false); ui_goto_page(PAGE_WIFI); }
static void scan_rescan_cb(lv_event_t *e)
{
    (void)e;
    if (wifi_mgr_is_scanning()) return;
    ui_flash_button(scanBtnRescan, C565(C_CYAN), false);
    wifi_mgr_start_scan();
}

void ui_build_scan_page(void)
{
    lv_obj_t *scr = lv_obj_create(nullptr);
    ui_style_screen(scr);
    ui_screens[PAGE_WIFI_SCAN] = scr;

    lv_obj_t *hdr = lv_label_create(scr);
    lv_label_set_text(hdr, "ESCANEAR WIFIS");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(hdr, 6, 4);

    scanStatus = lv_label_create(scr);
    lv_label_set_text(scanStatus, "");
    lv_obj_set_style_text_font(scanStatus, &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_color(scanStatus, C565(C_AMBER), LV_PART_MAIN);
    lv_obj_set_pos(scanStatus, 162, 6);

    scanEmptyMsg = lv_label_create(scr);
    lv_label_set_text(scanEmptyMsg, "Buscando redes...");
    lv_obj_set_style_text_font(scanEmptyMsg, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(scanEmptyMsg, C565(C_GRAY), LV_PART_MAIN);
    lv_obj_set_pos(scanEmptyMsg, 70, 96);

    for (int i = 0; i < WIFI_SCAN_MAX; i++) {
        int col = i % 2;
        int row = i / 2;
        int x = col ? 164 : 6;
        int y = 24 + row * 42;
        lv_obj_t *c = lv_button_create(scr);
        lv_obj_set_size(c, 150, 38);
        lv_obj_set_pos(c, x, y);
        lv_obj_set_style_radius(c, 6, LV_PART_MAIN);
        lv_obj_set_style_border_width(c, 1, LV_PART_MAIN);
        lv_obj_set_style_border_color(c, C565(C_BORDER), LV_PART_MAIN);
        lv_obj_set_style_bg_color(c, C565(C_BTN), LV_PART_MAIN);
        lv_obj_set_style_bg_color(c, C565(C_BTN_ON), SEL_MAIN_PRESSED);
        lv_obj_set_style_pad_all(c, 0, LV_PART_MAIN);
        lv_obj_set_style_shadow_width(c, 0, LV_PART_MAIN);
        lv_obj_add_event_cb(c, scan_item_cb, LV_EVENT_PRESSED, (void *)(intptr_t)i);

        lv_obj_t *nm = lv_label_create(c);
        lv_obj_set_style_text_font(nm, &lv_font_montserrat_12, LV_PART_MAIN);
        lv_obj_set_style_text_color(nm, C565(C_WHITE), LV_PART_MAIN);
        lv_obj_set_pos(nm, 5, 3);

        lv_obj_t *mt = lv_label_create(c);
        lv_obj_set_style_text_font(mt, &lv_font_montserrat_10, LV_PART_MAIN);
        lv_obj_set_style_text_color(mt, C565(C_GRAY), LV_PART_MAIN);
        lv_obj_set_pos(mt, 5, 20);

        lv_obj_add_flag(c, LV_OBJ_FLAG_HIDDEN);
        scanCards[i] = c;
        scanCardName[i] = nm;
        scanCardMeta[i] = mt;
    }

    scanBtnBack   = ui_make_button(scr, "< VOLVER",    6, 196, 150, 38, C565(C_BORDER), scan_back_cb, nullptr);
    scanBtnRescan = ui_make_button(scr, "REESCANEAR",164, 196, 150, 38, C565(C_CYAN),   scan_rescan_cb, nullptr);
}

void ui_update_scan_page(void)
{
    if (ui_current_page != PAGE_WIFI_SCAN) return;
    bool scanning = wifi_mgr_is_scanning();
    int count = wifi_mgr_get_scan_count();

    char sbuf[32];
    if (scanning) {
        snprintf(sbuf, sizeof(sbuf), "Escaneando...");
    } else {
        snprintf(sbuf, sizeof(sbuf), "%d redes", count);
    }
    ui_label_set_if_changed(scanStatus, sbuf);

    if (scanning || count == 0) {
        lv_obj_remove_flag(scanEmptyMsg, LV_OBJ_FLAG_HIDDEN);
        ui_label_set_if_changed(scanEmptyMsg, scanning ? "Buscando redes..." : "Sin redes encontradas");
        for (int i = 0; i < WIFI_SCAN_MAX; i++) lv_obj_add_flag(scanCards[i], LV_OBJ_FLAG_HIDDEN);
        return;
    }

    lv_obj_add_flag(scanEmptyMsg, LV_OBJ_FLAG_HIDDEN);
    for (int i = 0; i < WIFI_SCAN_MAX; i++) {
        wifi_scan_item_t item;
        if (i < count && wifi_mgr_get_scan_item(i, &item)) {
            lv_obj_remove_flag(scanCards[i], LV_OBJ_FLAG_HIDDEN);
            char nbuf[24], mbuf[28];
            snprintf(nbuf, sizeof(nbuf), "%.16s", item.ssid);
            snprintf(mbuf, sizeof(mbuf), "%ddBm %s", (int)item.rssi, item.open ? "OPEN" : "WPA");
            ui_label_set_if_changed(scanCardName[i], nbuf);
            ui_label_set_if_changed(scanCardMeta[i], mbuf);
            lv_color_t col = (item.rssi >= -65) ? C565(C_GREEN)
                           : (item.rssi >= -80 ? C565(C_AMBER) : C565(C_RED));
            lv_obj_set_style_border_color(scanCards[i], col, LV_PART_MAIN);
        } else {
            lv_obj_add_flag(scanCards[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
}

// ---------------------------------------------------------------------------
// Pagina 6: WIFI PASS (teclado QWERTY 320x240)
// ---------------------------------------------------------------------------
static const char *const kbdRowsLower[3] = { "1234567890", "qwertyuiop", "asdfghjkl" };
static const char *const kbdRowsUpper[3] = { "1234567890", "QWERTYUIOP", "ASDFGHJKL" };
static const char *const kbdRowsSym[3]   = { "!@#$%&*()-", "_+=/;:.,?'", "[]{}<>\\|~" };
static const int kbdRowKeys[3] = { 10, 10, 9 };

static const char *const *kbd_rows(void) { return kbdSym ? kbdRowsSym : (kbdShift ? kbdRowsUpper : kbdRowsLower); }
static const char *kbd_row4(void) { return kbdSym ? "\"^`*$#@" : (kbdShift ? "ZXCVBNM" : "zxcvbnm"); }

static lv_obj_t *passHdr = nullptr;
static lv_obj_t *passDisp = nullptr;
static lv_obj_t *passBtnBs = nullptr;
static lv_obj_t *passKeys[4][10] = {{nullptr}};
static lv_obj_t *passBtnMay = nullptr;
static lv_obj_t *passBtnSym = nullptr;
static lv_obj_t *passBtnCan = nullptr;
static lv_obj_t *passBtnSpc = nullptr;
static lv_obj_t *passBtnClr = nullptr;
static lv_obj_t *passBtnCon = nullptr;

static void pass_key_cb(lv_event_t *e)
{
    uintptr_t code = (uintptr_t)lv_event_get_user_data(e);
    int r = (int)(code >> 4);
    int k = (int)(code & 0xF);
    char ch = (r < 3) ? kbd_rows()[r][k] : kbd_row4()[k];
    size_t len = strlen(wifiPassBuf);
    if (len < sizeof(wifiPassBuf) - 1) {
        wifiPassBuf[len] = ch;
        wifiPassBuf[len + 1] = '\0';
    }
    audio_play_tap();
    pass_refresh_keyboard();
}

static void pass_bs_cb(lv_event_t *e)
{
    (void)e;
    size_t len = strlen(wifiPassBuf);
    if (len > 0) wifiPassBuf[len - 1] = '\0';
    audio_play_tap();
    pass_refresh_keyboard();
}

static void pass_may_cb(lv_event_t *e) { (void)e; kbdSym = false; kbdShift = !kbdShift; audio_play_tap(); pass_refresh_keyboard(); }
static void pass_sym_cb(lv_event_t *e) { (void)e; kbdSym = !kbdSym; audio_play_tap(); pass_refresh_keyboard(); }

static void pass_spc_cb(lv_event_t *e)
{
    (void)e;
    size_t len = strlen(wifiPassBuf);
    if (len < sizeof(wifiPassBuf) - 1) { wifiPassBuf[len] = ' '; wifiPassBuf[len + 1] = '\0'; }
    audio_play_tap();
    pass_refresh_keyboard();
}

static void pass_clr_cb(lv_event_t *e) { (void)e; wifiPassBuf[0] = '\0'; audio_play_tap(); pass_refresh_keyboard(); }
static void pass_can_cb(lv_event_t *e) { (void)e; ui_flash_button(passBtnCan, C565(C_BORDER), false); ui_goto_page(PAGE_WIFI_SCAN); }
static void pass_con_cb(lv_event_t *e)
{
    (void)e;
    ui_flash_button(passBtnCon, C565(C_GREEN), true);
    wifi_mgr_connect_custom(wifiSelectedSsid, wifiPassBuf);
    ui_goto_page(PAGE_WIFI);
}

static void pass_refresh_keyboard(void)
{
    if (!passHdr) return;
    char hbuf[48];
    snprintf(hbuf, sizeof(hbuf), "WIFI: %.24s", wifiSelectedSsid);
    ui_label_set_if_changed(passHdr, hbuf);

    size_t len = strlen(wifiPassBuf);
    const char *vis = (len > 24) ? (wifiPassBuf + (len - 24)) : wifiPassBuf;
    char pbuf[32];
    snprintf(pbuf, sizeof(pbuf), "%s_", vis);
    ui_label_set_if_changed(passDisp, pbuf);

    const char *const *rows = kbd_rows();
    for (int r = 0; r < 3; r++) {
        for (int k = 0; k < kbdRowKeys[r]; k++) {
            char s[2] = { rows[r][k], '\0' };
            ui_label_set_if_changed(ui_button_label(passKeys[r][k]), s);
        }
    }
    const char *r4 = kbd_row4();
    for (int k = 0; k < 7; k++) {
        char s[2] = { r4[k], '\0' };
        ui_label_set_if_changed(ui_button_label(passKeys[3][k]), s);
    }
    ui_button_set_accent(passBtnMay, (!kbdSym && kbdShift) ? C565(C_GREEN) : C565(C_BORDER));
    ui_button_set_accent(passBtnSym, kbdSym ? C565(C_GREEN) : C565(C_BORDER));
}

void ui_build_pass_page(void)
{
    lv_obj_t *scr = lv_obj_create(nullptr);
    ui_style_screen(scr);
    ui_screens[PAGE_WIFI_PASS] = scr;

    passHdr = lv_label_create(scr);
    lv_label_set_text(passHdr, "WIFI:");
    lv_obj_set_style_text_font(passHdr, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_pos(passHdr, 6, 2);

    lv_obj_t *pbox = make_panel(scr, 6, 20, 244, 28);
    passDisp = lv_label_create(pbox);
    lv_label_set_text(passDisp, "_");
    lv_obj_set_style_text_font(passDisp, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(passDisp, C565(C_CYAN), LV_PART_MAIN);
    lv_obj_set_pos(passDisp, 6, 5);

    passBtnBs = ui_make_button(scr, "DEL", 254, 20, 60, 28, C565(C_AMBER), pass_bs_cb, nullptr);

    // Filas 0, 1, 2
    for (int r = 0; r < 3; r++) {
        int n = kbdRowKeys[r];
        int kw = (r == 2) ? 32 : 30;
        int step = kw + 1;
        int x0 = (r == 2) ? 12 : 5;
        int y = 52 + r * 37;
        for (int k = 0; k < n; k++) {
            char s[2] = { kbdRowsLower[r][k], '\0' };
            lv_obj_t *btn = ui_make_button(scr, s, x0 + k * step, y, kw, 34,
                                           C565(C_BORDER), pass_key_cb,
                                           (void *)(uintptr_t)((r << 4) | k));
            passKeys[r][k] = btn;
        }
    }

    // Fila 3: MAY + 7 teclas + SYM (y=163)
    passBtnMay = ui_make_button(scr, "MAY", 4, 163, 42, 34, C565(C_BORDER), pass_may_cb, nullptr);
    lv_obj_set_style_text_font(ui_button_label(passBtnMay), &lv_font_montserrat_10, LV_PART_MAIN);
    for (int k = 0; k < 7; k++) {
        char s[2] = { "zxcvbnm"[k], '\0' };
        passKeys[3][k] = ui_make_button(scr, s, 49 + k * 31, 163, 30, 34,
                                        C565(C_BORDER), pass_key_cb,
                                        (void *)(uintptr_t)((3 << 4) | k));
    }
    passBtnSym = ui_make_button(scr, "SYM", 268, 163, 48, 34, C565(C_BORDER), pass_sym_cb, nullptr);
    lv_obj_set_style_text_font(ui_button_label(passBtnSym), &lv_font_montserrat_10, LV_PART_MAIN);

    // Fila 4: CANC / ESPACIO / CLR / CONECTAR (y=202)
    passBtnCan = ui_make_button(scr, "CANC",      4, 202,  66, 34, C565(C_RED),    pass_can_cb, nullptr);
    passBtnSpc = ui_make_button(scr, "ESPACIO",  74, 202, 104, 34, C565(C_BORDER), pass_spc_cb, nullptr);
    passBtnClr = ui_make_button(scr, "CLR",     182, 202,  48, 34, C565(C_AMBER),  pass_clr_cb, nullptr);
    passBtnCon = ui_make_button(scr, "CONECTAR",234, 202,  82, 34, C565(C_GREEN),  pass_con_cb, nullptr);
    lv_obj_set_style_text_font(ui_button_label(passBtnCan), &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_button_label(passBtnSpc), &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_button_label(passBtnClr), &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_button_label(passBtnCon), &lv_font_montserrat_10, LV_PART_MAIN);
}

void ui_update_pass_page(void)
{
    if (ui_current_page != PAGE_WIFI_PASS) return;
    pass_refresh_keyboard();
}
