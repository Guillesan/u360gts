#include <Arduino.h>
#include "esp_system.h"
#include "pins_config.h"
#include "display_thmi.h"
#include "hud.h"
#include "wifi_manager.h"

extern "C" {
void u360gts_init(void);
void tracker_loop(void);
extern uint8_t telemetry_frequency;
void esp32_adc_set_battery_mv(uint32_t mv);
}

static uint32_t lastHudMs = 0;
static uint32_t lastBatMs = 0;
static uint32_t batFilteredMv = 0;

static void battery_sample(void)
{
    // T-HMI: BAT_ADC (GPIO 5) through a 1:2 divider
    uint32_t mv = (uint32_t)analogReadMilliVolts(THMI_BAT_ADC) * 2;
    batFilteredMv = (batFilteredMv == 0) ? mv : (batFilteredMv * 7 + mv) / 8;
    esp32_adc_set_battery_mv(batFilteredMv);
    hud_set_battery_mv(batFilteredMv);
}

void setup()
{
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0); // never block, and never drop CLI output while the host opens the port
    delay(200);
    Serial.printf("[u360gts-thmi] Booting... reset_reason=%d\n", (int)esp_reset_reason());

    thmi_display_init();
    hud_init();

    Serial.println("[u360gts-thmi] Initializing u360gts core...");
    analogReadResolution(12);
    battery_sample();
    u360gts_init();
    hud_update();
    lastHudMs = millis();

    wifi_mgr_init();
    Serial.println("[u360gts-thmi] Ready!");
}

void loop()
{
    tracker_loop();
    wifi_mgr_loop();

    uint32_t now = millis();
    if (now - lastBatMs >= 250) {
        lastBatMs = now;
        battery_sample();
    }
    if (now - lastHudMs >= 50) {
        lastHudMs = now;
        hud_update();
    }

    delayMicroseconds(200);
}
