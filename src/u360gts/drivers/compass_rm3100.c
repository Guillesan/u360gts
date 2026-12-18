/*
 * PNI RM3100 I2C Magnetometer driver for u360gts (ESP32-P4 / ESP32-S3)
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"
#include "common/axis.h"
#include "common/printf.h"
#include "system.h"
#include "bus_i2c.h"
#include "sensor.h"
#include "compass.h"
#include "compass_rm3100.h"

#define RM3100_I2C_ADDR_MIN     0x20
#define RM3100_I2C_ADDR_MAX     0x23

#define RM3100_REG_POLL         0x00
#define RM3100_REG_CMM          0x01
#define RM3100_REG_CCX_MSB      0x04
#define RM3100_REG_TMRC         0x0B
#define RM3100_REG_MX2          0x24
#define RM3100_REG_STATUS       0x34
#define RM3100_REG_HSHAKE       0x35
#define RM3100_REG_REVID        0x36

#define RM3100_REVID_EXPECTED   0x22
#define RM3100_STATUS_DRDY      0x80
#define RM3100_POLL_ALL         0x70  // PMX|PMY|PMZ single measurement
#define RM3100_CMM_START_ALL    0x79  // CMX|CMY|CMZ + DRDY on all axes + START
#define RM3100_TMRC_37HZ        0x96  // ~37 Hz continuous update rate
#define RM3100_CYCLE_COUNT      200   // 0x00C8 (~75 LSB/uT)

static uint8_t rm3100Addr = RM3100_I2C_ADDR_MIN;
static uint8_t rm3100ReadMode = 0; // 0: Repeated START burst, 1: STOP+START burst, 2: byte-by-byte
static bool rm3100UsePollMode = false;
static bool rm3100HasLastValid = false;
static bool rm3100LoggedOk = false;
static int16_t rm3100LastMag[3] = {0, 0, 0};
static uint16_t rm3100NotReadyCount = 0;
static uint16_t rm3100FailPrintCnt = 0;
static uint8_t rm3100ConsecI2cFail = 0;

static uint8_t rm3100InitMask = 0;
static uint16_t rm3100InitCcX = 0;
static uint8_t rm3100InitTmrc = 0;
static uint8_t rm3100InitHshake = 0;
static uint8_t rm3100InitStatus = 0;

static int16_t clamp_int16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static bool rm3100WriteReg(uint8_t reg, uint8_t val)
{
    for (int attempt = 0; attempt < 3; attempt++) {
        if (i2cWrite(rm3100Addr, reg, val)) {
            return true;
        }
        delay(2);
    }
    return false;
}

static bool rm3100TryReadMode(uint8_t mode, uint8_t reg, uint8_t len, uint8_t *buf)
{
    if (mode == 0) {
        return i2cRead(rm3100Addr, reg, len, buf);
    }
    if (mode == 1) {
        return i2cReadStopStart(rm3100Addr, reg, len, buf);
    }
    // Mode 2: byte-by-byte read (Repeated START per byte, falling back to STOP+START per byte)
    for (uint8_t i = 0; i < len; i++) {
        uint8_t r = (uint8_t)(reg + i);
        if (!i2cRead(rm3100Addr, r, 1, &buf[i]) && !i2cReadStopStart(rm3100Addr, r, 1, &buf[i])) {
            return false;
        }
    }
    return true;
}

static bool rm3100ReadBytes(uint8_t reg, uint8_t len, uint8_t *buf)
{
    if (rm3100TryReadMode(rm3100ReadMode, reg, len, buf)) {
        return true;
    }
    for (uint8_t mode = 0; mode < 3; mode++) {
        if (mode == rm3100ReadMode) {
            continue;
        }
        delay(1);
        if (rm3100TryReadMode(mode, reg, len, buf)) {
            rm3100ReadMode = mode;
            return true;
        }
    }
    return false;
}

static void rm3100LogFailure(const char *stage, uint8_t status)
{
    rm3100FailPrintCnt++;
    if ((rm3100FailPrintCnt % 20) == 1) {
        printf("[rm3100] fail=%s err=0x%X st=0x%02X init=0x%X cc=%u tmrc=0x%02X hs=0x%02X ist=0x%02X mode=%d poll=%d\n",
               stage, i2cGetLastError(), status, rm3100InitMask, rm3100InitCcX,
               rm3100InitTmrc, rm3100InitHshake, rm3100InitStatus,
               (int)rm3100ReadMode, (int)rm3100UsePollMode);
    }
}

void rm3100Init(void)
{
    rm3100ReadMode = 0;
    rm3100UsePollMode = false;
    rm3100HasLastValid = false;
    rm3100LoggedOk = false;
    rm3100NotReadyCount = 0;
    rm3100FailPrintCnt = 0;
    rm3100ConsecI2cFail = 0;
    rm3100InitMask = 0;
    rm3100InitCcX = 0;
    rm3100InitTmrc = 0;
    rm3100InitHshake = 0;
    rm3100InitStatus = 0;

    // Stop CMM before configuring cycle counts
    if (rm3100WriteReg(RM3100_REG_CMM, 0x00)) {
        rm3100InitMask |= 0x01;
    }
    delay(5);

    uint8_t cc[6] = {
        (uint8_t)(RM3100_CYCLE_COUNT >> 8), (uint8_t)(RM3100_CYCLE_COUNT & 0xFF),
        (uint8_t)(RM3100_CYCLE_COUNT >> 8), (uint8_t)(RM3100_CYCLE_COUNT & 0xFF),
        (uint8_t)(RM3100_CYCLE_COUNT >> 8), (uint8_t)(RM3100_CYCLE_COUNT & 0xFF)
    };
    bool ccOk = false;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (i2cWriteBuffer(rm3100Addr, RM3100_REG_CCX_MSB, 6, cc)) {
            ccOk = true;
            break;
        }
        delay(2);
    }
    if (!ccOk) {
        ccOk = true;
        for (uint8_t i = 0; i < 6; i++) {
            if (!rm3100WriteReg((uint8_t)(RM3100_REG_CCX_MSB + i), cc[i])) {
                ccOk = false;
            }
            delay(1);
        }
    }
    if (ccOk) {
        rm3100InitMask |= 0x02;
    }
    delay(2);

    if (rm3100WriteReg(RM3100_REG_TMRC, RM3100_TMRC_37HZ)) {
        rm3100InitMask |= 0x04;
    }
    delay(2);

    // Verify CCX, TMRC, HSHAKE before starting CMM (register writes/reads after CMM can stop it)
    uint8_t ccRead[2] = {0, 0};
    if (rm3100ReadBytes(RM3100_REG_CCX_MSB, 2, ccRead)) {
        rm3100InitCcX = ((uint16_t)ccRead[0] << 8) | ccRead[1];
    }
    rm3100ReadBytes(RM3100_REG_TMRC, 1, &rm3100InitTmrc);
    rm3100ReadBytes(RM3100_REG_HSHAKE, 1, &rm3100InitHshake);

    if (rm3100WriteReg(RM3100_REG_CMM, RM3100_CMM_START_ALL)) {
        rm3100InitMask |= 0x08;
    }
    delay(45);

    rm3100ReadBytes(RM3100_REG_STATUS, 1, &rm3100InitStatus);
    if ((rm3100InitStatus & RM3100_STATUS_DRDY) == 0) {
        // Fallback to single-measurement POLL mode if CMM did not assert DRDY
        rm3100WriteReg(RM3100_REG_CMM, 0x00);
        delay(2);
        rm3100WriteReg(RM3100_REG_POLL, RM3100_POLL_ALL);
        delay(30);
        rm3100ReadBytes(RM3100_REG_STATUS, 1, &rm3100InitStatus);
        if ((rm3100InitStatus & RM3100_STATUS_DRDY) != 0) {
            rm3100UsePollMode = true;
        }
    }
}

static bool rm3100ReacquireAddr(void)
{
    for (uint8_t addr = RM3100_I2C_ADDR_MIN; addr <= RM3100_I2C_ADDR_MAX; addr++) {
        if (addr == rm3100Addr) continue;
        if (!i2cProbe(addr)) continue;
        uint8_t revid = 0;
        if ((i2cRead(addr, RM3100_REG_REVID, 1, &revid) ||
             i2cReadStopStart(addr, RM3100_REG_REVID, 1, &revid)) &&
            revid == RM3100_REVID_EXPECTED) {
            printf("[rm3100] addr drifted 0x%02X -> 0x%02X\n", rm3100Addr, addr);
            rm3100Addr = addr;
            return true;
        }
    }
    return false;
}

bool rm3100Read(int16_t *magData)
{
    uint8_t status = 0;
    uint8_t buf[9];

    // Never zero magData on failure: compass.c returns early and the HUD/PID
    // would compute atan2(0,0) + offset (a bogus fixed heading).

    if (!rm3100ReadBytes(RM3100_REG_STATUS, 1, &status)) {
        // Floating AD0/AD1 pin can flip RM3100 between 0x20..0x23 at runtime;
        // re-acquire the active address immediately on NACK.
        if (rm3100ReacquireAddr() && rm3100ReadBytes(RM3100_REG_STATUS, 1, &status)) {
            rm3100ConsecI2cFail = 0;
        } else {
            rm3100ConsecI2cFail++;
            rm3100LogFailure("ST", 0);
            if (rm3100HasLastValid && rm3100ConsecI2cFail < 5) {
                memcpy(magData, rm3100LastMag, sizeof(rm3100LastMag));
                return true;
            }
            return false;
        }
    }
    rm3100ConsecI2cFail = 0;

    if ((status & RM3100_STATUS_DRDY) == 0) {
        rm3100NotReadyCount++;
        if (rm3100NotReadyCount == 3) {
            if (rm3100UsePollMode) {
                i2cWrite(rm3100Addr, RM3100_REG_POLL, RM3100_POLL_ALL);
            } else {
                i2cWrite(rm3100Addr, RM3100_REG_CMM, RM3100_CMM_START_ALL);
            }
        } else if (rm3100NotReadyCount == 6) {
            rm3100UsePollMode = true;
            i2cWrite(rm3100Addr, RM3100_REG_CMM, 0x00);
            delay(2);
            i2cWrite(rm3100Addr, RM3100_REG_POLL, RM3100_POLL_ALL);
        }
        rm3100LogFailure("DRDY0", status);
        if (rm3100HasLastValid && rm3100NotReadyCount < 5) {
            memcpy(magData, rm3100LastMag, sizeof(rm3100LastMag));
            return true;
        }
        return false;
    }

    if (!rm3100ReadBytes(RM3100_REG_MX2, 9, buf)) {
        rm3100LogFailure("MX2", status);
        return false;
    }

    if (rm3100UsePollMode) {
        i2cWrite(rm3100Addr, RM3100_REG_POLL, RM3100_POLL_ALL);
    }

    int32_t rawX = ((int32_t)((int8_t)buf[0]) << 16) | ((int32_t)buf[1] << 8) | buf[2];
    int32_t rawY = ((int32_t)((int8_t)buf[3]) << 16) | ((int32_t)buf[4] << 8) | buf[5];
    int32_t rawZ = ((int32_t)((int8_t)buf[6]) << 16) | ((int32_t)buf[7] << 8) | buf[8];

    // Scale 24-bit counts (>> 2) so ~18.75 LSB/uT fits comfortably in int16_t
    magData[X] = clamp_int16(rawX >> 2);
    magData[Y] = clamp_int16(rawY >> 2);
    magData[Z] = clamp_int16(rawZ >> 2);

    memcpy(rm3100LastMag, magData, sizeof(rm3100LastMag));
    rm3100HasLastValid = true;
    rm3100NotReadyCount = 0;

    if (!rm3100LoggedOk) {
        rm3100LoggedOk = true;
        printf("[rm3100] OK addr=0x%02X mode=%d poll=%d cc=%u raw=%d,%d,%d\n",
               rm3100Addr, (int)rm3100ReadMode, (int)rm3100UsePollMode, rm3100InitCcX,
               magData[X], magData[Y], magData[Z]);
    }

    return true;
}

bool rm3100Detect(mag_t *mag)
{
    for (uint8_t addr = RM3100_I2C_ADDR_MIN; addr <= RM3100_I2C_ADDR_MAX; addr++) {
        if (!i2cProbe(addr)) {
            continue;
        }
        uint8_t revid = 0;
        if ((i2cRead(addr, RM3100_REG_REVID, 1, &revid) ||
             i2cReadStopStart(addr, RM3100_REG_REVID, 1, &revid)) &&
            revid == RM3100_REVID_EXPECTED) {
            rm3100Addr = addr;
            mag->init = rm3100Init;
            mag->read = rm3100Read;
            return true;
        }
    }
    return false;
}
