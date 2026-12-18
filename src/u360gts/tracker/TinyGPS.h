/*
TinyGPS - a small GPS library for Arduino providing basic NMEA parsing
Based on work by and "distance_to" and "course_to" courtesy of Maarten Lamers.
Suggestion to add satellites(), course_to(), and cardinal(), by Matt Monson.
Precision improvements suggested by Wayne Holder.
Copyright (C) 2008-2013 Mikal Hart
All rights reserved.

This library is free software; you can redistribute it and/or
modify it under the terms of the GNU Lesser General Public
License as published by the Free Software Foundation; either
version 2.1 of the License, or (at your option) any later version.

This library is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
Lesser General Public License for more details.

You should have received a copy of the GNU Lesser General Public
License along with this library; if not, write to the Free Software
Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

#ifndef TRACKER_TINYGPS_H
#define TRACKER_TINYGPS_H

#include <stdint.h>
#include <stdbool.h>

#define _GPS_VERSION 13 // software version of this library
#define _GPS_MPH_PER_KNOT 1.15077945
#define _GPS_MPS_PER_KNOT 0.51444444
#define _GPS_KMPH_PER_KNOT 1.852
#define _GPS_MILES_PER_METER 0.00062137112
#define _GPS_KM_PER_METER 0.001
// #define _GPS_NO_STATS
#define _GPRMC_TERM   "GPRMC"
#define _GPGGA_TERM   "GPGGA"
#define _GNGGA_TERM   "GNGGA"

#define GPS_INVALID_AGE 0xFFFFFFFF
#define GPS_INVALID_ANGLE 999999999
#define GPS_INVALID_ALTITUDE 999999999
#define GPS_INVALID_DATE 0
#define GPS_INVALID_TIME 0xFFFFFFFF
#define GPS_INVALID_SPEED 999999999
#define GPS_INVALID_FIX_TIME 0xFFFFFFFF
#define GPS_INVALID_SATELLITES 0xFF
#define GPS_INVALID_HDOP 0xFFFFFFFF

/* Las definiciones reales de estas variables viven en TinyGPS.c
 * (antes eran definiciones tentativas en esta cabecera; Fase 1 del plan
 * de refactorización). Las centinelas GPS_INVALID_F_* se movieron a
 * TinyGPS.c como static const. */

  // properties
  extern unsigned long _time, _new_time;
  extern unsigned long _date, _new_date;
  extern long _latitude, _new_latitude;
  extern long _longitude, _new_longitude;
  extern unsigned short _fixtype, _new_fixtype;
  extern long _altitude, _new_altitude;
  extern unsigned long  _speed, _new_speed;
  extern unsigned long  _course, _new_course;
  extern unsigned long  _hdop, _new_hdop;
  extern unsigned short _numsats, _new_numsats;

  extern unsigned long _last_time_fix, _new_time_fix;
  extern unsigned long _last_position_fix, _new_position_fix;

  // parsing state variables
  extern uint8_t _parity;
  extern bool _is_checksum_term;
  extern char _term[15];
  extern uint8_t _sentence_type;
  extern uint8_t _term_number;
  extern uint8_t _term_offset;
  extern bool _gps_data_good;
  extern uint8_t _fix_type;

#ifndef _GPS_NO_STATS
  // statistics
  extern unsigned long _encoded_characters;
  extern unsigned short _good_sentences;
  extern unsigned short _failed_checksum;
  extern unsigned short _passed_checksum;
#endif

  /*bool encode(char c); // process one character received from GPS

  //TinyGPS &operator << (char c) {encode(c); return *this;}*/

  // lat/long in MILLIONTHs of a degree and age of fix in milliseconds
  // (note: versions 12 and earlier gave lat/long in 100,000ths of a degree.
  void get_position(long *latitude, long *longitude, unsigned long *fix_age);

  // date as ddmmyy, time as hhmmsscc, and age in milliseconds
  void get_datetime(unsigned long *date, unsigned long *time, unsigned long *age);

  // signed altitude in centimeters (from GPGGA sentence)
  inline long altitude() { return _altitude; }

  // course in last full GPRMC sentence in 100th of a degree
  inline unsigned long course() { return _course; }

  // speed in last full GPRMC sentence in 100ths of a knot
  inline unsigned long speed() { return _speed; }

  // satellites used in last full GPGGA sentence
  uint8_t satellites();

  // horizontal dilution of precision in 100ths
  inline unsigned long hdop() { return _hdop; }

  void f_get_position(float *latitude, float *longitude, unsigned long *fix_age);
  void crack_datetime(int *year, uint8_t *month, uint8_t *day,
    uint8_t *hour, uint8_t *minute, uint8_t *second, uint8_t *hundredths, unsigned long *fix_age);
  float f_altitude(void);
  float f_course(void);
  float f_speed_knots(void);
  float f_speed_mph(void);
  float f_speed_mps(void);
  float f_speed_kmph(void);
  float f_hdop(void);
  uint8_t f_fixtype(void);

  uint8_t get_sentence_type(void);
  //static int library_version() { return _GPS_VERSION; }

  float distance_between (float lat1, float long1, float lat2, float long2);
  float course_to (float lat1, float long1, float lat2, float long2);
  static const char *cardinal(float course);

#ifndef _GPS_NO_STATS
  // Named TinyGPS_stats in this fork (TinyGPS.c); the original
  // library's 'stats' name does not exist here.
  void TinyGPS_stats(unsigned long *chars, unsigned short *sentences, unsigned short *failed_cs);
#endif

  enum {_GPS_SENTENCE_GPGGA, _GPS_SENTENCE_GNGGA, _GPS_SENTENCE_GPRMC, _GPS_SENTENCE_OTHER};

  bool TinyGPS_encode(char c);

  // internal utilities
  /*int from_hex(char a);
  unsigned long parse_decimal();
  unsigned long parse_degrees();
  bool term_complete();
  bool gpsisdigit(char c);
  long gpsatol(const char *str);
  int gpsstrcmp(const char *str1, const char *str2);*/

#endif // TRACKER_TINYGPS_H

