/*
 * This file is part of u360gts, aka amv-open360tracker 32bits:
 * https://github.com/raul-ortega/amv-open360tracker-32bits
 *
 * MAVLink v1 (0xFE) + MAVLink v2 (0xFD) parser for GPS_RAW_INT, GLOBAL_POSITION_INT, ATTITUDE.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "config.h"
#include "telemetry.h"
#include "Arduino.h"

#define MAVLINK_STX_V1 0xFE
#define MAVLINK_STX_V2 0xFD

#define MAV_MSG_GPS_RAW_INT         24
#define MAV_MSG_ATTITUDE            30
#define MAV_MSG_GLOBAL_POSITION_INT 33

#define MAV_CRC_GPS_RAW_INT         24
#define MAV_CRC_ATTITUDE            39
#define MAV_CRC_GLOBAL_POSITION_INT 104

typedef enum {
    MAV_PARSE_IDLE = 0,
    MAV_PARSE_HDR,
    MAV_PARSE_PAYLOAD,
    MAV_PARSE_CRC1,
    MAV_PARSE_CRC2,
    MAV_PARSE_SIG
} mav_parse_state_t;

static mav_parse_state_t parseState = MAV_PARSE_IDLE;
static bool isV2 = false;
static uint8_t hdrBuf[9];
static uint8_t hdrIdx = 0;
static uint8_t hdrLen = 0;
static uint8_t payloadLen = 0;
static uint8_t incompatFlags = 0;
static uint32_t msgId = 0;
static uint8_t payloadBuf[256];
static uint16_t payloadIdx = 0;
static uint8_t sigRemaining = 0;
static uint16_t rxCrc = 0;
static uint16_t calcCrc = 0;

static void crc_init(uint16_t *crc)
{
    *crc = 0xFFFF;
}

static void crc_accumulate(uint8_t data, uint16_t *crc)
{
    uint8_t tmp = data ^ (uint8_t)(*crc & 0xFF);
    tmp ^= (tmp << 4);
    *crc = (*crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4);
}

static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static int32_t read_i32(const uint8_t *p)
{
    uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return (int32_t)v;
}

static float read_f32(const uint8_t *p)
{
    float f;
    memcpy(&f, p, sizeof(f));
    return f;
}

static int get_crc_extra(uint32_t id)
{
    switch (id) {
        case MAV_MSG_GPS_RAW_INT:         return MAV_CRC_GPS_RAW_INT;
        case MAV_MSG_ATTITUDE:            return MAV_CRC_ATTITUDE;
        case MAV_MSG_GLOBAL_POSITION_INT: return MAV_CRC_GLOBAL_POSITION_INT;
        default:                          return -1;
    }
}

static void handle_mavlink_frame(uint32_t id, const uint8_t *p)
{
    switch (id) {
        case MAV_MSG_GPS_RAW_INT:
            // Status fields are always updated
            telemetry_speed = read_u16(&p[24]) / 100;
            telemetry_fixtype = p[28];
            telemetry_sats = p[29];
            // Position only with a valid 2D/3D fix: never overwrite a good
            // GLOBAL_POSITION_INT with zeros, and never clear a pending fix.
            if (telemetry_fixtype >= 2) {
                int32_t lat = read_i32(&p[8]) / 10;
                int32_t lon = read_i32(&p[12]) / 10;
                if (lat != 0 || lon != 0) {
                    telemetry_lat = lat;
                    telemetry_lon = lon;
                    telemetry_alt = (int16_t)(read_i32(&p[16]) / 1000);
                    gotAlt = true;
                    gotFix = true;
                }
            }
            break;

        case MAV_MSG_GLOBAL_POSITION_INT: {
            int32_t lat = read_i32(&p[4]) / 10;
            int32_t lon = read_i32(&p[8]) / 10;
            if (lat != 0 || lon != 0) {
                telemetry_lat = lat;
                telemetry_lon = lon;
                telemetry_alt = (int16_t)(read_i32(&p[12]) / 1000);
                gotAlt = true;
                gotFix = true;
            }
            break;
        }

        case MAV_MSG_ATTITUDE:
            telemetry_roll = read_f32(&p[4]);
            telemetry_pitch = read_f32(&p[8]);
            telemetry_yaw = read_f32(&p[12]);
            telemetry_course = degrees(telemetry_yaw);
            break;
    }
}

void mavlink_encodeTargetData(uint8_t c)
{
    switch (parseState) {
        case MAV_PARSE_IDLE:
            if (c == MAVLINK_STX_V1) {
                isV2 = false;
                hdrLen = 5;
                hdrIdx = 0;
                crc_init(&calcCrc);
                parseState = MAV_PARSE_HDR;
            } else if (c == MAVLINK_STX_V2) {
                isV2 = true;
                hdrLen = 9;
                hdrIdx = 0;
                crc_init(&calcCrc);
                parseState = MAV_PARSE_HDR;
            }
            break;

        case MAV_PARSE_HDR:
            hdrBuf[hdrIdx++] = c;
            crc_accumulate(c, &calcCrc);
            if (hdrIdx >= hdrLen) {
                payloadLen = hdrBuf[0];
                if (isV2) {
                    incompatFlags = hdrBuf[1];
                    msgId = (uint32_t)hdrBuf[6] | ((uint32_t)hdrBuf[7] << 8) | ((uint32_t)hdrBuf[8] << 16);
                } else {
                    incompatFlags = 0;
                    msgId = hdrBuf[4];
                }
                memset(payloadBuf, 0, sizeof(payloadBuf));
                payloadIdx = 0;
                parseState = (payloadLen > 0) ? MAV_PARSE_PAYLOAD : MAV_PARSE_CRC1;
            }
            break;

        case MAV_PARSE_PAYLOAD:
            payloadBuf[payloadIdx++] = c;
            crc_accumulate(c, &calcCrc);
            if (payloadIdx >= payloadLen) {
                parseState = MAV_PARSE_CRC1;
            }
            break;

        case MAV_PARSE_CRC1:
            rxCrc = c;
            parseState = MAV_PARSE_CRC2;
            break;

        case MAV_PARSE_CRC2: {
            rxCrc |= ((uint16_t)c << 8);
            int extra = get_crc_extra(msgId);
            if (extra >= 0) {
                crc_accumulate((uint8_t)extra, &calcCrc);
                if (rxCrc == calcCrc) {
                    handle_mavlink_frame(msgId, payloadBuf);
                } else {
                    telemetry_failed_cs++;
                }
            }
            if (isV2 && (incompatFlags & 0x01)) {
                sigRemaining = 13;
                parseState = MAV_PARSE_SIG;
            } else {
                parseState = MAV_PARSE_IDLE;
            }
            break;
        }

        case MAV_PARSE_SIG:
            if (--sigRemaining == 0) {
                parseState = MAV_PARSE_IDLE;
            }
            break;
    }
}
