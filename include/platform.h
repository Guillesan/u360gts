#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#if defined(ESP32P4) || defined(ESP32S3)

// STM32 compatibility types so Cleanflight / u360gts headers compile unmodified
typedef void GPIO_TypeDef;
typedef int IRQn_Type;
typedef int USART_TypeDef;
typedef void DMA_Channel_TypeDef;
typedef void SPI_TypeDef;
typedef void TIM_TypeDef;
typedef void ADC_TypeDef;
typedef int FLASH_Status;
typedef enum { DISABLE = 0, ENABLE = !DISABLE } FunctionalState;

#define USART1 ((USART_TypeDef *)1)
#define USART2 ((USART_TypeDef *)2)
#define USART3 ((USART_TypeDef *)3)

#define SPI1 ((SPI_TypeDef *)1)
#define SPI2 ((SPI_TypeDef *)2)

#define GPIOA ((GPIO_TypeDef *)1)
#define GPIOB ((GPIO_TypeDef *)2)
#define GPIOC ((GPIO_TypeDef *)3)

extern volatile uint8_t esp32_virtual_home_btn;
extern volatile uint8_t esp32_virtual_menu_btn;
static inline uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *port, uint16_t pin) {
    (void)port;
    if (pin == 0x0200) return esp32_virtual_home_btn ? 0 : 1; // Pin_9 (active low)
    if (pin == 0x0100) return esp32_virtual_menu_btn ? 0 : 1; // Pin_8 (active low)
    return 1;
}

// Chip Unique ID placeholders for ESP32-P4 (populated or fixed)
#define U_ID_0 ((uint32_t)0x32503401)
#define U_ID_1 ((uint32_t)0x47554954)
#define U_ID_2 ((uint32_t)0x55333630)
#if defined(ESP32S3)
#define SystemCoreClock 240000000UL
#else
#define SystemCoreClock 360000000UL
#endif

#ifndef __disable_irq
#define __disable_irq()
#endif
#ifndef __enable_irq
#define __enable_irq()
#endif

#endif // ESP32P4 || ESP32S3

#include "target.h"
