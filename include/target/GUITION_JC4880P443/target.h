#pragma once

#define TARGET_BOARD_IDENTIFIER "JCP4"

// Guition JC4880P443 JP1 Expansion Header Pinout (3.3V only!)
// Avoids MIPI-DSI, GT911 I2C (7,8), Backlight (23), LCD_RST (5), SDMMC (39-44), and strapping pin (35)

#define SERVO_PAN_GPIO_PIN      28
#define SERVO_TILT_GPIO_PIN     29

// Dedicated external I2C bus for magnetometer (HMC5883L / QMC5883L)
#define USE_I2C
#define I2C_DEVICE              (I2CDEV_1)
#define I2C_EXT_SDA_PIN         30
#define I2C_EXT_SCL_PIN         31
#define I2C_EXT_FREQ_HZ         400000

// UART1: Telemetry input (supports hardware inversion on ESP32-P4)
#define USE_USART1
#define UART1_TX_PIN            32
#define UART1_RX_PIN            33

// UART2: Local GPS (NMEA / UBLOX)
#define USE_USART2
#define UART2_TX_PIN            49
#define UART2_RX_PIN            50

// USART3: virtual port (no pins). Everything written to it is broadcast over
// Wi-Fi UDP (telemetry forwarding / protocol conversion to a GCS).
#define USE_USART3
#define UART3_TX_PIN            -1
#define UART3_RX_PIN            -1

// Beeper & Status LED on JP1
#define BEEPER
#define BEEP_GPIO_PIN           51
#define BEEP_GPIO               ((GPIO_TypeDef *)0)
#define BEEP_PIN                51
#define BEEP_PERIPHERAL         0

#define LED0
#define LED0_GPIO_PIN           52
#define LED0_GPIO               ((GPIO_TypeDef *)0)
#define LED0_PIN                52
#define LED0_PERIPHERAL         0

// Compass alignments
#define MAG
#define USE_MAG_AK8975
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883L
#define USE_MAG_RM3100
#define MAG_HMC5883_ALIGN       CW270_DEG
#define MAG_QMC5883L_ALIGN      CW180_DEG

#define USABLE_TIMER_CHANNEL_COUNT 4

#define USE_VCP
#define USE_CLI
// Arduino.h already defines DISPLAY (0x1) in C++ units; only define it for C units
#ifndef DISPLAY
#define DISPLAY
#endif
#define SERIAL_PORT_COUNT       4
