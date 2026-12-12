#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    WIFI_TARGET_ELRS = 0,
    WIFI_TARGET_MLRS = 1,
} wifi_target_t;

void wifi_mgr_init(void);
void wifi_mgr_loop(void);
void wifi_mgr_set_target(wifi_target_t target);
wifi_target_t wifi_mgr_get_target(void);
void wifi_mgr_reconnect(void);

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
