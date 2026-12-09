#include <stdint.h>
#include <stdbool.h>
#include "platform.h"
#include "drivers/adc.h"
#include "drivers/adc_impl.h"
#include "drivers/bus_spi.h"

adc_config_t adcConfig[ADC_CHANNEL_COUNT];
volatile uint16_t adcValues[ADC_CHANNEL_COUNT];

void adcInit(drv_adc_config_t *init)
{
    (void)init;
    for (int i = 0; i < ADC_CHANNEL_COUNT; i++) {
        adcValues[i] = 0;
    }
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

uint8_t spiTransferByte(SPI_TypeDef *instance, uint8_t in)
{
    (void)instance;
    (void)in;
    return 0xFF;
}

bool spiTransfer(SPI_TypeDef *instance, uint8_t *out, const uint8_t *in, int len)
{
    (void)instance; (void)out; (void)in; (void)len;
    return false;
}
