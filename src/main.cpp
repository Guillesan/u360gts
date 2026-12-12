#include <Arduino.h>
#include <Wire.h>
#include "esp_system.h"
#include "pins_config.h"
#include "lcd/st7701_lcd.h"
#include "touch/gt911_touch.h"
#include "hud.h"
#include "wifi_manager.h"
#include "audio_ui.h"

extern "C" {
void u360gts_init(void);
void tracker_loop(void);
}

static st7701_lcd lcd(LCD_RST);
static gt911_touch touch(TP_I2C_SDA, TP_I2C_SCL, TP_RST, TP_INT);
static uint32_t lastHudMs = 0;

void setup()
{
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0); // never block, and never drop CLI output while the host opens the port
    Serial0.begin(115200); // UART0 / USB-UART bridge (CLI mirror)
    delay(200);
    Serial.printf("[u360gts-p4] Booting... reset_reason=%d\n", (int)esp_reset_reason());
    Serial0.printf("[u360gts-p4] Booting... reset_reason=%d\n", (int)esp_reset_reason());

    // Initialize I2C_NUM_0 for GT911 touch controller (GPIO 7/8)
    Wire.begin(TP_I2C_SDA, TP_I2C_SCL);
    Wire.setClock(100000);

    lcd.begin();
    lcd.fillScreen(0x0000);

    touch.begin();
    audio_ui_init();
    hud_init(&lcd);

    Serial.println("[u360gts-p4] Initializing u360gts core...");
    u360gts_init();
    hud_update(&lcd, &touch);
    lastHudMs = millis();

    wifi_mgr_init();
    Serial.println("[u360gts-p4] Ready!");
    Serial0.println("[u360gts-p4] Ready! (CLI: send RRR)");
}

void loop()
{
    tracker_loop();
    wifi_mgr_loop();

    uint32_t now = millis();
    if (now - lastHudMs >= 30) {
        lastHudMs = now;
        hud_update(&lcd, &touch);
    }

    delayMicroseconds(200);
}
