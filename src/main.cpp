#include <Arduino.h>
#include "esp_system.h"
#include "nvs_flash.h"
#include "esp_task_wdt.h"
#include "pins_config.h"
#include "display_thmi.h"
#include "ui/ui_lvgl.h"
#include "wifi_manager.h"

extern "C" {
void u360gts_init(void);
void tracker_loop(void);
void u360gtsWdtBootGuard(void);
extern uint8_t telemetry_frequency;
void esp32_adc_set_battery_mv(uint32_t mv);
}

static uint32_t lastBatMs = 0;
static uint32_t batFilteredMv = 0;

static void battery_sample(void)
{
    // T-HMI: BAT_ADC (GPIO 5) through a 1:2 divider
    uint32_t mv = (uint32_t)analogReadMilliVolts(THMI_BAT_ADC) * 2;
    batFilteredMv = (batFilteredMv == 0) ? mv : (batFilteredMv * 7 + mv) / 8;
    esp32_adc_set_battery_mv(batFilteredMv);
    ui_set_battery_mv(batFilteredMv);
}

void setup()
{
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0); // never block, and never drop CLI output while the host opens the port
    delay(50);
    Serial.printf("[u360gts-thmi] Booting... reset_reason=%d\n", (int)esp_reset_reason());

    thmi_display_init();
    ui_lvgl_init();

    Serial.println("[u360gts-thmi] Initializing u360gts core...");
    analogReadResolution(12);
    battery_sample();
    u360gts_init();

    // Guard de boot-loop por watchdog (3 reinicios consecutivos -> parada con log)
    u360gtsWdtBootGuard();

    wifi_mgr_init();

    // Limpiar contador de fallos de failureMode tras arranque exitoso
    {
        nvs_handle_t h;
        if (nvs_open("u360gts", NVS_READWRITE, &h) == ESP_OK) {
            nvs_erase_key(h, "fail_count");
            nvs_commit(h);
            nvs_close(h);
        }
    }

    // Watchdog de la task del loop (10 s)
    {
        esp_task_wdt_config_t wdtCfg = {
            .timeout_ms     = 10000,
            .idle_core_mask = 0x01,
            .trigger_panic  = true,
        };
        esp_err_t werr = esp_task_wdt_reconfigure(&wdtCfg);
        if (werr != ESP_OK) {
            Serial.printf("[wdt] AVISO: reconfigure devolvio %d\n", (int)werr);
        }
        enableLoopWDT();
        Serial.println("[wdt] watchdog de la task del loop activo (timeout 10 s)");
    }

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

    ui_lvgl_loop();

    delayMicroseconds(200);
}
