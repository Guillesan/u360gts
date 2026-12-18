#pragma once

// Fase 14 (P2-17): fuente única de verdad de los prototipos compartidos
// entre el núcleo C (u360gts) y la capa ESP32-P4 (C++). Antes vivían
// copias duplicadas en serial_esp32p4.c, wifi_manager.cpp y el propio
// fichero de definición.
//
// Propiedad de cada símbolo:
//  - esp32_usb_*:  drivers_esp32p4/usb_cdc_bridge.cpp (puente USB CDC:
//                  Serial HWCDC + espejo Serial0/UART0).
//  - esp32_tcp_*:  wifi_manager.cpp (ring buffer de la CLI Wi-Fi, TCP 23).
//  - esp32_udp_telemetry_push: drivers_esp32p4/serial_esp32p4.c (ring que
//                  inyecta la telemetría UDP recibida en el UART1).
//  - esp32_udp_out_write:      wifi_manager.cpp (broadcast UDP FWD del
//                  USART3 virtual).
//  - cliMode:      u360gts/io/serial_cli.c (1 = CLI activa; el ring de
//                  telemetría se pausa para mantener limpia la entrada).

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

void esp32_usb_begin(void);
uint8_t esp32_usb_available(void);
uint8_t esp32_usb_read(void);
void esp32_usb_write(uint8_t ch);
void esp32_usb_print(const char *str);

uint8_t esp32_tcp_available(void);
uint8_t esp32_tcp_read(void);
void esp32_tcp_write(uint8_t ch);

void esp32_udp_telemetry_push(const uint8_t *data, size_t len);
void esp32_udp_out_write(uint8_t ch);

extern uint8_t cliMode;

#ifdef __cplusplus
}
#endif