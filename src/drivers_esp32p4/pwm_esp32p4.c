#include <stdint.h>
#include <stdbool.h>
#include "platform.h"
#include "drivers/timer.h"
#include "drivers/pwm_mapping.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_rx.h"

#include "driver/ledc.h"

static pwmOutputConfiguration_t pwmOutCfg;
static uint32_t servoPeriodUs = 20000; // 50 Hz default

static const int servoGpios[2] = {
    SERVO_PAN_GPIO_PIN,
    SERVO_TILT_GPIO_PIN
};

pwmOutputConfiguration_t *pwmInit(drv_pwm_config_t *init)
{
    uint16_t rate = (init && init->servoPwmRate > 0) ? init->servoPwmRate : 50;
    if (rate > 333) rate = 333;
    servoPeriodUs = 1000000UL / rate;

    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .duty_resolution  = LEDC_TIMER_14_BIT,
        .timer_num        = LEDC_TIMER_0,
        .freq_hz          = rate,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t ch_cfg = {
            .gpio_num       = servoGpios[i],
            .speed_mode     = LEDC_LOW_SPEED_MODE,
            .channel        = (ledc_channel_t)i,
            .intr_type      = LEDC_INTR_DISABLE,
            .timer_sel      = LEDC_TIMER_0,
            .duty           = 0,
            .hpoint         = 0
        };
        ledc_channel_config(&ch_cfg);
        pwmWriteServo((uint8_t)i, (init && init->servoCenterPulse > 0) ? init->servoCenterPulse : 1500);
    }

    pwmOutCfg.servoCount = 2;
    pwmOutCfg.motorCount = 0;
    return &pwmOutCfg;
}

void pwmWriteServo(uint8_t index, uint16_t value)
{
    if (index >= 2) return;
    if (value < 500) value = 500;
    if (value > 2500) value = 2500;

    // 14-bit resolution = 16384 ticks per servoPeriodUs
    uint32_t duty = ((uint32_t)value * 16384UL) / servoPeriodUs;
    if (duty > 16383) duty = 16383;

    ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)index, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)index);
}

void pwmWriteMotor(uint8_t index, uint16_t value)
{
    (void)index;
    (void)value;
}

void pwmShutdownPulsesForAllMotors(uint8_t motorCount)
{
    (void)motorCount;
}

void pwmCompleteOneshotMotorUpdate(uint8_t motorCount)
{
    (void)motorCount;
}

bool isMotorBrushed(uint16_t motorPwmRate)
{
    (void)motorPwmRate;
    return false;
}

void pwmRxInit(inputFilteringMode_e initialInputFilteringMode)
{
    (void)initialInputFilteringMode;
}

uint16_t pwmRead(uint8_t channel)
{
    (void)channel;
    return 0;
}

uint16_t ppmRead(uint8_t channel)
{
    (void)channel;
    return 0;
}

bool isPWMDataBeingReceived(void)
{
    return false;
}
