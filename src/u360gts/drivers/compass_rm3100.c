/*
 * PNI RM3100 I2C Magnetometer driver for u360gts (ESP32-P4)
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"
#include "common/axis.h"
#include "system.h"
#include "bus_i2c.h"
#include "sensor.h"
#include "compass.h"
#include "compass_rm3100.h"

#define RM3100_I2C_ADDR_MIN     0x20
#define RM3100_I2C_ADDR_MAX     0x23

#define RM3100_REG_CMM          0x01
#define RM3100_REG_CCX_MSB      0x04
#define RM3100_REG_TMRC         0x0B
#define RM3100_REG_MX2          0x24
#define RM3100_REG_STATUS       0x34
#define RM3100_REG_REVID        0x36

#define RM3100_REVID_EXPECTED   0x22
#define RM3100_STATUS_DRDY      0x80
#define RM3100_CMM_START_ALL    0x79  // CMX|CMY|CMZ + DRDY on all axes + START
#define RM3100_TMRC_75HZ        0x95  // ~75 Hz continuous update rate
#define RM3100_CYCLE_COUNT      200   // 0x00C8 (~75 LSB/uT)

static uint8_t rm3100Addr = RM3100_I2C_ADDR_MIN;

static int16_t clamp_int16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

void rm3100Init(void)
{
    // Stop CMM before configuring cycle counts
    i2cWrite(rm3100Addr, RM3100_REG_CMM, 0x00);

    uint8_t cc[6] = {
        (uint8_t)(RM3100_CYCLE_COUNT >> 8), (uint8_t)(RM3100_CYCLE_COUNT & 0xFF),
        (uint8_t)(RM3100_CYCLE_COUNT >> 8), (uint8_t)(RM3100_CYCLE_COUNT & 0xFF),
        (uint8_t)(RM3100_CYCLE_COUNT >> 8), (uint8_t)(RM3100_CYCLE_COUNT & 0xFF)
    };
    i2cWriteBuffer(rm3100Addr, RM3100_REG_CCX_MSB, 6, cc);
    i2cWrite(rm3100Addr, RM3100_REG_TMRC, RM3100_TMRC_75HZ);
    i2cWrite(rm3100Addr, RM3100_REG_CMM, RM3100_CMM_START_ALL);
}

bool rm3100Read(int16_t *magData)
{
    uint8_t status = 0;
    uint8_t buf[9];

    magData[X] = 0;
    magData[Y] = 0;
    magData[Z] = 0;

    if (!i2cRead(rm3100Addr, RM3100_REG_STATUS, 1, &status)) {
        return false;
    }
    if ((status & RM3100_STATUS_DRDY) == 0) {
        return false;
    }
    if (!i2cRead(rm3100Addr, RM3100_REG_MX2, 9, buf)) {
        return false;
    }

    int32_t rawX = ((int32_t)((int8_t)buf[0]) << 16) | ((int32_t)buf[1] << 8) | buf[2];
    int32_t rawY = ((int32_t)((int8_t)buf[3]) << 16) | ((int32_t)buf[4] << 8) | buf[5];
    int32_t rawZ = ((int32_t)((int8_t)buf[6]) << 16) | ((int32_t)buf[7] << 8) | buf[8];

    // Scale 24-bit counts (>> 2) so ~18.75 LSB/uT fits comfortably in int16_t
    magData[X] = clamp_int16(rawX >> 2);
    magData[Y] = clamp_int16(rawY >> 2);
    magData[Z] = clamp_int16(rawZ >> 2);

    return true;
}

bool rm3100Detect(mag_t *mag)
{
    for (uint8_t addr = RM3100_I2C_ADDR_MIN; addr <= RM3100_I2C_ADDR_MAX; addr++) {
        uint8_t revid = 0;
        if (i2cRead(addr, RM3100_REG_REVID, 1, &revid) && revid == RM3100_REVID_EXPECTED) {
            rm3100Addr = addr;
            mag->init = rm3100Init;
            mag->read = rm3100Read;
            return true;
        }
    }
    return false;
}
