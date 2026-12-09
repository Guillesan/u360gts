#include <stdint.h>
#include <stdbool.h>
#include "platform.h"
#include "drivers/adc.h"
#include "drivers/adc_impl.h"
#include "drivers/bus_spi.h"

// adcConfig[] / adcValues[] are defined in u360gts/drivers/adc.c (USE_ADC)

void adcInit(drv_adc_config_t *init)
{
    (void)init;
    for (int i = 0; i < ADC_CHANNEL_COUNT; i++) {
        adcValues[i] = 0;
        adcConfig[i].dmaIndex = i;
        adcConfig[i].enabled = false;
    }
    adcConfig[ADC_BATTERY].enabled = true;
}

// Called from the Arduino side with the real battery voltage (mV).
// Emulates the original STM32 front end (11:1 divider into a 12-bit 3.3V ADC)
// so u360gts' batteryAdcToVoltage() with the default vbat_scale (110) gives
// the right value and vbat_scale stays user-tunable from the CLI.
void esp32_adc_set_battery_mv(uint32_t mv)
{
    uint32_t raw = (mv * 4095UL) / (11UL * 3300UL);
    if (raw > 4095) raw = 4095;
    adcValues[ADC_BATTERY] = (uint16_t)raw;
}

bool spiInit(SPI_TypeDef *instance)
{
    (void)instance;
    return false;
}

void spiSetDivisor(SPI_TypeDef *instance, uint16_t divisor)
{
    (void)instance;
    (void)divisor;
}

__attribute__((weak)) uint8_t spiTransferByte(SPI_TypeDef *instance, uint8_t in)
{
    (void)instance;
    (void)in;
    return 0xFF;
}

__attribute__((weak)) bool spiTransfer(SPI_TypeDef *instance, uint8_t *out, const uint8_t *in, int len)
{
    (void)instance; (void)out; (void)in; (void)len;
    return false;
}
