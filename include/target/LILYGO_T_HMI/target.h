#pragma once

#define TARGET_BOARD_IDENTIFIER "THMI"
#define TARGET_CONFIG

// LilyGO T-HMI free expansion / Grove GPIOs
// Avoids ST7789 8-bit (6-8, 38-42, 45-48), XPT2046 (1-4, 9), SD (11-13), PWR (10, 14), USB (19-20), OPI PSRAM (26-37)

#define SERVO_PAN_GPIO_PIN      15
#define SERVO_TILT_GPIO_PIN     16

// External I2C bus (I2C_NUM_1) for Compass (RM3100 / QMC5883L / HMC5883L)
#define USE_I2C
#define I2C_DEVICE              I2CDEV_1
#define I2C_EXT_SDA_PIN         17
#define I2C_EXT_SCL_PIN         18

// UART1: Telemetry input (Grove / Serial)
#define USE_USART1
#define UART1_TX_PIN            43
#define UART1_RX_PIN            44

// UART2: Local GPS RX (NMEA / UBLOX) on GPIO 21
#define USE_USART2
#define UART2_TX_PIN            -1
#define UART2_RX_PIN            21

// USART3: virtual port (no pins). Everything written to it is broadcast over
// Wi-Fi UDP (telemetry forwarding / protocol conversion to a GCS).
#define USE_USART3
#define UART3_TX_PIN            -1
#define UART3_RX_PIN            -1

// Battery voltage: T-HMI BAT_ADC on GPIO 5 (1:2 divider), fed to u360gts VBAT
#define USE_ADC

#define USE_PWM
#ifndef USE_SERVOS
#define USE_SERVOS
#endif

#define DEFAULT_FEATURES        (FEATURE_SERVO_TILT | FEATURE_GPS | FEATURE_TELEMETRY | FEATURE_AUTODETECT)
#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#ifndef SERIAL_RX
#define SERIAL_RX
#endif

// Magnetometer support
#define MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883L
#define USE_MAG_RM3100
#define MAG_HMC5883_ALIGN       CW270_DEG
#define MAG_QMC5883L_ALIGN      CW180_DEG
#define MAG_RM3100_ALIGN        CW180_DEG_FLIP

#define USABLE_TIMER_CHANNEL_COUNT 4

#define USE_VCP
#define USE_CLI
// Arduino.h already defines DISPLAY (0x1) in C++ units; only define it for C units
#ifndef DISPLAY
#define DISPLAY
#endif
#define SERIAL_PORT_COUNT       4
