#include <stdint.h>
#include <stdbool.h>
#include "platform.h"
#include "drivers/gpio.h"
#include "drivers/light_led.h"
#include "drivers/sound_beeper.h"

#include "driver/gpio.h"

static bool led0State = false;
static bool beeperInverted = false;
static int beeperPin = -1;
volatile uint8_t esp32_virtual_home_btn = 0;
volatile uint8_t esp32_virtual_menu_btn = 0;

void gpioExtiLineConfig(uint8_t portsrc, uint8_t pinsrc)
{
    (void)portsrc;
    (void)pinsrc;
}

void gpioPinRemapConfig(uint32_t remap, bool enable)
{
    (void)remap;
    (void)enable;
}

void digitalHi(GPIO_TypeDef *p, uint16_t i)
{
    (void)p;
    if (i < 56) {
        gpio_set_level((gpio_num_t)i, 1);
    }
}

void digitalLo(GPIO_TypeDef *p, uint16_t i)
{
    (void)p;
    if (i < 56) {
        gpio_set_level((gpio_num_t)i, 0);
    }
}

void digitalToggle(GPIO_TypeDef *p, uint16_t i)
{
    (void)p;
    if (i < 56) {
        int cur = gpio_get_level((gpio_num_t)i);
        gpio_set_level((gpio_num_t)i, cur ? 0 : 1);
    }
}

uint16_t digitalIn(GPIO_TypeDef *p, uint16_t i)
{
    (void)p;
    if (i < 56) {
        return (uint16_t)gpio_get_level((gpio_num_t)i);
    }
    return 0;
}

void ledInit(void)
{
#ifdef LED0_GPIO_PIN
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED0_GPIO_PIN),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    gpio_set_level((gpio_num_t)LED0_GPIO_PIN, 0);
    led0State = false;
#endif
}

void ledToggle(uint8_t led)
{
    if (led == 0) {
        led0State = !led0State;
#ifdef LED0_GPIO_PIN
        gpio_set_level((gpio_num_t)LED0_GPIO_PIN, led0State ? 1 : 0);
#endif
    }
}

void ledSet(uint8_t led, bool state)
{
    if (led == 0) {
        led0State = state;
#ifdef LED0_GPIO_PIN
        gpio_set_level((gpio_num_t)LED0_GPIO_PIN, state ? 1 : 0);
#endif
    }
}

void initBeeperHardware(beeperConfig_t *config)
{
    if (!config) return;
    beeperInverted = config->isInverted;
#ifdef BEEP_GPIO_PIN
    beeperPin = BEEP_GPIO_PIN;
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << beeperPin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    gpio_set_level((gpio_num_t)beeperPin, beeperInverted ? 1 : 0);
#endif
}

void beeperInit(beeperConfig_t *config)
{
    initBeeperHardware(config);
}

void systemBeep(bool onoff)
{
    if (beeperPin < 0) return;
    int level = onoff ? (beeperInverted ? 0 : 1) : (beeperInverted ? 1 : 0);
    gpio_set_level((gpio_num_t)beeperPin, level);
}
