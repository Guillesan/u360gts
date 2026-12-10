#include <stdint.h>
#include <stdbool.h>
#include "platform.h"
#include "common/axis.h"
#include "common/maths.h"
#include "drivers/sensor.h"
#include "drivers/accgyro.h"
#include "drivers/compass.h"
#include "drivers/timer.h"
#include "drivers/pwm_rx.h"
#include "drivers/serial.h"
#include "rx/rx.h"
#include "io/escservo.h"
#include "io/rc_controls.h"
#include "io/gimbal.h"
#include "io/serial.h"
#include "io/gps.h"
#include "sensors/sensors.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/gyro.h"
#include "sensors/acceleration.h"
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

extern uint16_t pwmPan0;
extern uint16_t pwmPanCalibrationPulse;

uint16_t hud_get_protocol(void)
{
    return masterConfig.telemetry_protocol;
}

void hud_set_protocol(uint16_t proto)
{
    DISABLE_PROTOCOL(masterConfig.telemetry_protocol);
    masterConfig.telemetry_protocol = proto;
    ENABLE_PROTOCOL(masterConfig.telemetry_protocol);
}

void hud_start_cal_mag(void)
{
    pwmPan0 = masterConfig.pan0;
    pwmPanCalibrationPulse = masterConfig.pan_calibration_pulse;
    ENABLE_STATE(CALIBRATE_MAG);
}

void hud_start_cal_pan(void)
{
    pwmPan0 = masterConfig.pan0;
    pwmPanCalibrationPulse = masterConfig.pan_calibration_pulse;
    ENABLE_STATE(CALIBRATE_PAN);
}

bool hud_is_calibrating_mag(void)
{
    // Upstream 11.5+: CALIBRATE_MAG only triggers; the run is TP_CALIBRATING_MAG
    return STATE(CALIBRATE_MAG) || PROTOCOL(TP_CALIBRATING_MAG);
}

bool hud_is_calibrating_pan(void)
{
    return STATE(CALIBRATE_PAN) || PROTOCOL(TP_CALIBRATING_PAN0) || PROTOCOL(TP_CALIBRATING_MAXPAN);
}

bool hud_has_mag(void)
{
    return sensors(SENSOR_MAG) != 0;
}

int16_t hud_get_offset(void)
{
    return masterConfig.offset;
}

void hud_set_offset(int16_t off)
{
    masterConfig.offset = off;
}

void hud_save_config(void)
{
    writeEEPROM();
}

// ---------------------------------------------------------------------------
// Settings page helpers (replaces the original OLED menu entries)
// ---------------------------------------------------------------------------
#include "tracker/protocol_detection.h"

extern serialPort_t *trackerSerial;
extern const uint32_t baudRates[];
extern int16_t getOffset(int16_t offset_master, int8_t offset_trim);
extern void setEpsMode(void);

void hud_offset_step(int16_t delta)
{
    int16_t off = masterConfig.offset + delta;
    while (off > 180) off -= 360;
    while (off < -180) off += 360;
    masterConfig.offset = off;
    OFFSET = getOffset(masterConfig.offset, masterConfig.offset_trim);
}

int16_t hud_get_effective_offset(void)
{
    return OFFSET;
}

uint32_t hud_get_tlm_baud(void)
{
    return baudRates[masterConfig.serialConfig.portConfigs[0].msp_baudrateIndex];
}

uint32_t hud_cycle_tlm_baud(void)
{
    uint8_t idx = masterConfig.serialConfig.portConfigs[0].msp_baudrateIndex;
    idx++;
    if (idx < BAUD_1200 || idx > BAUD_250000) idx = BAUD_1200;
    masterConfig.serialConfig.portConfigs[0].msp_baudrateIndex = idx;
    if (trackerSerial) {
        serialSetBaudRate(trackerSerial, baudRates[idx]);
    }
    return baudRates[idx];
}

bool hud_feature_enabled(uint32_t mask)
{
    return (masterConfig.enabledFeatures & mask) != 0;
}

void hud_feature_toggle(uint32_t mask)
{
    if (masterConfig.enabledFeatures & mask) featureClear(mask);
    else featureSet(mask);
    latchActiveFeatures();

    if (mask == FEATURE_AUTODETECT) {
        if (feature(FEATURE_AUTODETECT)) enableProtocolDetection(masterConfig.telemetry_protocol);
        else disableProtocolDetection();
    }
    if (mask == FEATURE_EPS) {
        setEpsMode();
    }
}
