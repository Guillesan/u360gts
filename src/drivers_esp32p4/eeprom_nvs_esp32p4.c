#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_err.h"

#define U360GTS_EEPROM_SIZE 0x1000
uint8_t esp32_eeprom_buf[U360GTS_EEPROM_SIZE];

static bool nvs_inited = false;

static void ensure_nvs_init(void)
{
    if (nvs_inited) return;
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err == ESP_OK) {
        nvs_inited = true;
    }
}

void esp32_nvs_load(void)
{
    ensure_nvs_init();
    memset(esp32_eeprom_buf, 0xFF, sizeof(esp32_eeprom_buf));

    nvs_handle_t h;
    if (nvs_open("u360gts", NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(esp32_eeprom_buf);
        nvs_get_blob(h, "eeprom", esp32_eeprom_buf, &len);
        nvs_close(h);
    }
}

bool esp32_nvs_save(void)
{
    ensure_nvs_init();
    nvs_handle_t h;
    if (nvs_open("u360gts", NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_set_blob(h, "eeprom", esp32_eeprom_buf, sizeof(esp32_eeprom_buf));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return (err == ESP_OK);
}
