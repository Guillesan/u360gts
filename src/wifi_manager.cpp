#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <stdio.h>
#include "wifi_manager.h"

extern "C" void esp32_udp_telemetry_push(const uint8_t *data, size_t len);

#define ELRS_SSID "ExpressLRS TX Backpack 0D213D"
#define ELRS_PASS "expresslrs"

#define MLRS_SSID "mLRS-4054 AP UDP"
#define MLRS_PASS ""

#define UDP_PORT_ELRS 5005
#define UDP_PORT_MLRS 14550

static wifi_target_t currentTarget = WIFI_TARGET_ELRS;
static WiFiUDP udpElrs;
static WiFiUDP udpMlrs;
static bool udpStarted = false;
static uint32_t udpPacketCount = 0;
static uint32_t lastReconnectAttemptMs = 0;
static bool wifiStarted = false;

void wifi_mgr_init(void)
{
    wifiStarted = false;
    wifi_mgr_reconnect();
}

void wifi_mgr_reconnect(void)
{
    if (!wifiStarted) {
        WiFi.mode(WIFI_STA);
        WiFi.setTxPower(WIFI_POWER_8_5dBm);
        WiFi.setAutoReconnect(true);
        wifiStarted = true;
    } else {
        WiFi.disconnect(false);
        delay(50);
    }
    if (currentTarget == WIFI_TARGET_ELRS) {
        WiFi.begin(ELRS_SSID, ELRS_PASS);
    } else {
        WiFi.begin(MLRS_SSID, MLRS_PASS);
    }
    lastReconnectAttemptMs = millis();
}

void wifi_mgr_set_target(wifi_target_t target)
{
    currentTarget = target;
    wifi_mgr_reconnect();
}

wifi_target_t wifi_mgr_get_target(void)
{
    return currentTarget;
}

static uint32_t lastLoopMs = 0;

void wifi_mgr_loop(void)
{
    if (!wifiStarted) return;

    uint32_t now = millis();
    if (WiFi.status() == WL_CONNECTED) {
        if (!udpStarted) {
            udpElrs.begin(UDP_PORT_ELRS);
            udpMlrs.begin(UDP_PORT_MLRS);
            udpStarted = true;
        }
        int sz;
        while ((sz = udpElrs.parsePacket()) > 0) {
            uint8_t buf[256];
            while (udpElrs.available()) {
                int n = udpElrs.read(buf, sizeof(buf));
                if (n > 0) {
                    esp32_udp_telemetry_push(buf, (size_t)n);
                }
            }
            udpPacketCount++;
        }
        while ((sz = udpMlrs.parsePacket()) > 0) {
            uint8_t buf[256];
            while (udpMlrs.available()) {
                int n = udpMlrs.read(buf, sizeof(buf));
                if (n > 0) {
                    esp32_udp_telemetry_push(buf, (size_t)n);
                }
            }
            udpPacketCount++;
        }
    } else if (now - lastLoopMs >= 100) {
        lastLoopMs = now;
        if (now - lastReconnectAttemptMs >= 10000) {
            wifi_mgr_reconnect();
        }
    }
}

bool wifi_mgr_is_connected(void)
{
    if (!wifiStarted) return false;
    return WiFi.status() == WL_CONNECTED;
}

const char *wifi_mgr_get_target_ssid(void)
{
    return (currentTarget == WIFI_TARGET_ELRS) ? ELRS_SSID : MLRS_SSID;
}

void wifi_mgr_get_ip(char *buf, size_t len)
{
    if (wifiStarted && WiFi.status() == WL_CONNECTED) {
        IPAddress ip = WiFi.localIP();
        snprintf(buf, len, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    } else {
        snprintf(buf, len, "0.0.0.0");
    }
}

int wifi_mgr_get_rssi(void)
{
    if (wifiStarted && WiFi.status() == WL_CONNECTED) {
        return WiFi.RSSI();
    }
    return 0;
}

uint32_t wifi_mgr_get_udp_packets(void)
{
    return udpPacketCount;
}
