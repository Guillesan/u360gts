/*
 * PNI RM3100 I2C Magnetometer driver for u360gts (ESP32-P4)
 */
#pragma once

bool rm3100Detect(mag_t *mag);
void rm3100Init(void);
bool rm3100Read(int16_t *magData);
