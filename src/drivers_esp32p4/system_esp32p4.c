#include <stdint.h>
#include <stdbool.h>
#include "platform.h"
#include "drivers/system.h"
#include "drivers/timer.h"

#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/ets_sys.h"

uint32_t hse_value = 0;
uint32_t cachedRccCsrValue = 0;

void systemInit(void)
{
    // ESP-IDF / Arduino runtime initializes clocks & timers
}

void failureMode(uint8_t mode)
{
    (void)mode;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void systemReset(void)
{
    esp_restart();
}

void systemResetToBootloader(void)
{
    esp_restart();
}

bool isMPUSoftReset(void)
{
    return false;
}

void enableGPIOPowerUsageAndNoiseReductions(void)
{
}

void registerExtiCallbackHandler(IRQn_Type irqn, extiCallbackHandlerFunc *fn)
{
    (void)irqn;
    (void)fn;
}

void unregisterExtiCallbackHandler(IRQn_Type irqn, extiCallbackHandlerFunc *fn)
{
    (void)irqn;
    (void)fn;
}

void timerInit(void)
{
}

void u360gts_timerStart(void)
{
}

void inverterSet(bool on)
{
    (void)on;
}

void initInverter(void)
{
}
