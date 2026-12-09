#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "platform.h"

#include "common/axis.h"
#include "common/color.h"
#include "common/atomic.h"
#include "common/maths.h"
#include "common/printf.h"
#include "common/utils.h"

#include "drivers/sensor.h"
#include "drivers/system.h"
#include "drivers/gpio.h"
#include "drivers/light_led.h"
#include "drivers/sound_beeper.h"
#include "drivers/timer.h"
#include "drivers/serial.h"
#include "drivers/serial_softserial.h"
#include "drivers/serial_uart.h"
#include "drivers/compass.h"
#include "drivers/accgyro.h"
#include "drivers/pwm_mapping.h"
#include "drivers/pwm_rx.h"
#include "drivers/adc.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_spi.h"

#include "rx/rx.h"
#include "io/serial.h"
#include "io/gps.h"
#include "io/escservo.h"
#include "io/rc_controls.h"
#include "io/gimbal.h"
#include "io/serial_cli.h"
#include "sensors/sensors.h"
#include "sensors/barometer.h"
#include "sensors/compass.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/initialisation.h"
#include "telemetry/telemetry.h"
#include "flight/pid.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/failsafe.h"
#include "flight/navigation.h"
#include "config/runtime_config.h"
#include "config/config.h"
#include "config/config_profile.h"
#include "config/config_master.h"
#include "build_config.h"

uint8_t motorControlEnable = false;
drv_pwm_config_t pwm_params;
uint32_t previousTime = 0;
uint16_t cycleTime = 0;
uint32_t currentTime = 0;
float dT;

void printfSupportInit(void);
void timerInit(void);
void u360gts_timerStart(void);
void telemetryInit(void);
void serialInit(serialConfig_t *initialSerialConfig, bool softserialEnabled);
void cliInit(serialConfig_t *serialConfig);
void failsafeInit(rxConfig_t *intialRxConfig, uint16_t deadband3d_throttle);
pwmOutputConfiguration_t *pwmInit(drv_pwm_config_t *init);
void mixerInit(mixerMode_e mixerMode, motorMixer_t *customMotorMixers, servoMixer_t *customServoMixers);
void rxInit(rxConfig_t *rxConfig, modeActivationCondition_t *modeActivationConditions);
void gpsInit(serialConfig_t *serialConfig, gpsConfig_t *initialGpsConfig);
void navigationInit(gpsProfile_t *initialGpsProfile, pidProfile_t *pidProfile);
void imuInit(void);
void tracker_setup(void);

void u360gts_init(void)
{
    printfSupportInit();
    initEEPROM();
    ensureEEPROMContainsValidData();
    readEEPROM();

    i2cSetOverclock(masterConfig.i2c_overclock);
    systemInit();
    latchActiveFeatures();
    ledInit();
    delay(50);

    timerInit();
    serialInit(&masterConfig.serialConfig, false);
    mixerInit(masterConfig.mixerMode, masterConfig.customMotorMixer, masterConfig.customServoMixer);

    memset(&pwm_params, 0, sizeof(pwm_params));
    pwm_params.useVbat = feature(FEATURE_VBAT);
    pwm_params.useRSSIADC = feature(FEATURE_RSSI_ADC);
    pwm_params.useServos = isMixerUsingServos();
    pwm_params.servoCenterPulse = masterConfig.escAndServoConfig.servoCenterPulse;
    pwm_params.servoPwmRate = masterConfig.servo_pwm_rate;
    pwm_params.motorPwmRate = masterConfig.motor_pwm_rate;
    pwm_params.idlePulse = masterConfig.escAndServoConfig.mincommand;

    pwmRxInit(masterConfig.inputFilteringMode);
    pwmInit(&pwm_params);

#ifdef BEEPER
    beeperConfig_t beeperConfig = {
        .gpioPeripheral = BEEP_PERIPHERAL,
        .gpioPin = BEEP_PIN,
        .gpioPort = BEEP_GPIO,
        .gpioMode = Mode_Out_PP,
        .isInverted = false
    };
    beeperInit(&beeperConfig);
#endif

#ifdef USE_I2C
    i2cInit(I2C_DEVICE);
#endif

#ifdef USE_ADC
    drv_adc_config_t adc_params;
    memset(&adc_params, 0, sizeof(adc_params));
    adcInit(&adc_params);
#endif

    initBoardAlignment(&masterConfig.boardAlignment);

    sensorsAutodetect(
        &masterConfig.sensorAlignmentConfig,
        masterConfig.gyro_lpf,
        masterConfig.acc_hardware,
        masterConfig.mag_hardware,
        masterConfig.baro_hardware,
        currentProfile->mag_declination
    );

#ifdef MAG
    if (sensors(SENSOR_MAG)) {
        compassInit();
    }
#endif

    imuInit();

#ifdef USE_CLI
    cliInit(&masterConfig.serialConfig);
#endif

    failsafeInit(&masterConfig.rxConfig, masterConfig.flight3DConfig.deadband3d_throttle);
    rxInit(&masterConfig.rxConfig, currentProfile->modeActivationConditions);

#ifdef GPS
    if (feature(FEATURE_GPS)) {
        gpsInit(&masterConfig.serialConfig, &masterConfig.gpsConfig);
        navigationInit(&currentProfile->gpsProfile, &currentProfile->pidProfile);
    }
#endif

#ifdef TELEMETRY
    if (feature(FEATURE_TELEMETRY)) {
        telemetryInit();
    }
#endif

    previousTime = micros();
    u360gts_timerStart();

    ENABLE_STATE(SMALL_ANGLE);
    DISABLE_ARMING_FLAG(PREVENT_ARMING);

    if (feature(FEATURE_VBAT | FEATURE_CURRENT_METER)) {
        batteryInit(&masterConfig.batteryConfig);
    }

    latchActiveFeatures();
    motorControlEnable = true;

    tracker_setup();
}
