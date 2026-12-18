#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef enum {
    WIFI_TARGET_ELRS = 0,
    WIFI_TARGET_MLRS = 1,
    WIFI_TARGET_CUSTOM = 2,
} wifi_target_t;

#define WIFI_SCAN_MAX 8

typedef struct {
    char ssid[33];
    int32_t rssi;
    bool open;
} wifi_scan_item_t;

// Puertos UDP de entrada (Fase 14, P2-18): movidos aquí desde
// wifi_manager.cpp para que la UI los muestre sin literales. El puerto
// de salida FWD (14555) y la CLI TCP (23) siguen en el .cpp (expuestos
// vía wifi_mgr_get_fwd_port()/wifi_mgr_get_cli_port()).
#define UDP_PORT_ELRS 5005
#define UDP_PORT_MLRS 14550

void wifi_mgr_init(void);
void wifi_mgr_loop(void);
void wifi_mgr_set_target(wifi_target_t target);
wifi_target_t wifi_mgr_get_target(void);
void wifi_mgr_connect_custom(const char *ssid, const char *pass);
void wifi_mgr_reconnect(void);

// Async Wi-Fi network scan (non-blocking, safe with 10 s Task WDT)
void wifi_mgr_start_scan(void);
bool wifi_mgr_is_scanning(void);
int wifi_mgr_get_scan_count(void);
bool wifi_mgr_get_scan_item(int idx, wifi_scan_item_t *out);

bool wifi_mgr_is_connected(void);
const char *wifi_mgr_get_target_ssid(void);
void wifi_mgr_get_ip(char *buf, size_t len);
int wifi_mgr_get_rssi(void);
uint32_t wifi_mgr_get_udp_packets(void);
uint32_t wifi_mgr_get_fwd_packets(void);
uint16_t wifi_mgr_get_fwd_port(void);
const char *wifi_mgr_get_ap_ssid(void);
int wifi_mgr_get_ap_clients(void);
bool wifi_mgr_get_ap_enabled(void);
void wifi_mgr_set_ap_enabled(bool en);
float wifi_mgr_get_txpower_dbm(void);
float wifi_mgr_cycle_txpower(void);
uint32_t wifi_mgr_get_sta_drops(void);
uint8_t wifi_mgr_get_sta_last_reason(void);
uint16_t wifi_mgr_get_cli_port(void);
bool wifi_mgr_cli_client_connected(void);
