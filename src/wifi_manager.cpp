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
// Telemetry forwarding output (u360gts FUNCTION_TELEMETRY_FORWARD on USART3).
// Not 14550 on purpose: the ELRS backpack / mLRS listen there and would relay
// our packets up to the aircraft.
#define UDP_PORT_FWD  14555

// Own access point (AP+STA): GCS / phone connect here to get the forwarded
// telemetry. Subnet 192.168.50.x so it never clashes with mLRS (192.168.4.x)
// or the ELRS backpack (10.0.0.x).
#if defined(LILYGO_T_HMI)
#define AP_SSID "u360gts-THMI"
#else
#define AP_SSID "u360gts-P4"
#endif
#define AP_PASS "UkaPikaPony"
static const IPAddress AP_IP(192, 168, 50, 1);
static const IPAddress AP_MASK(255, 255, 255, 0);
static const IPAddress AP_BCAST(192, 168, 50, 255);
static bool apStarted = false;
static bool staWasConnected = false;

static wifi_target_t currentTarget = WIFI_TARGET_ELRS;
static WiFiUDP udpElrs;
static WiFiUDP udpMlrs;
static bool udpStarted = false;
static uint32_t udpPacketCount = 0;
static uint32_t lastReconnectAttemptMs = 0;
static bool wifiStarted = false;

static WiFiUDP udpOut;
static uint8_t udpOutBuf[512];
static size_t udpOutLen = 0;
static uint32_t udpOutLastByteMs = 0;
static uint32_t udpOutPackets = 0;

extern "C" void esp32_udp_out_write(uint8_t ch)
{
    if (udpOutLen < sizeof(udpOutBuf)) {
        udpOutBuf[udpOutLen++] = ch;
    }
    udpOutLastByteMs = millis();
}

static void udp_send(const IPAddress &dst)
{
    udpOut.beginPacket(dst, UDP_PORT_FWD);
    udpOut.write(udpOutBuf, udpOutLen);
    udpOut.endPacket();
}

static void udp_out_flush(void)
{
    if (udpOutLen == 0) return;
    // Send when a burst ends (5 ms idle) or the buffer is half full
    if (udpOutLen < 256 && (millis() - udpOutLastByteMs) < 5) return;

    bool sent = false;
    // 1) Own AP (u360gts-xxx) when someone is connected to it
    if (apStarted && WiFi.softAPgetStationNum() > 0) {
        udp_send(AP_BCAST);
        sent = true;
    }
    // 2) The link network (ELRS backpack / mLRS) we are a client of
    if (WiFi.status() == WL_CONNECTED) {
        IPAddress ip = WiFi.localIP();
        IPAddress mask = WiFi.subnetMask();
        IPAddress bcast((uint32_t)ip | ~(uint32_t)mask);
        udp_send(bcast);
        sent = true;
    }
    udpOutLen = 0;
    if (sent) udpOutPackets++;
}

void wifi_mgr_init(void)
{
    wifiStarted = false;
    wifi_mgr_reconnect();
}

void wifi_mgr_reconnect(void)
{
    if (!wifiStarted) {
        WiFi.mode(WIFI_AP_STA);
#if defined(GUITION_JC4880P443)
        WiFi.setTxPower(WIFI_POWER_8_5dBm); // needed on Guition P4 + C6 (esp_hosted)
#else
        WiFi.setSleep(false);
#endif
        WiFi.setAutoReconnect(true);
        WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
        apStarted = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
        Serial.printf("[wifi] AP %s %s (%s)\n", AP_SSID, apStarted ? "UP" : "FAILED",
                      WiFi.softAPIP().toString().c_str());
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
    bool staConnected = (WiFi.status() == WL_CONNECTED);
    if (staConnected != staWasConnected) {
        staWasConnected = staConnected;
        if (staConnected) {
            Serial.printf("[wifi] STA connected to %s ch=%d rssi=%d ip=%s | AP %s ch=%d\n",
                          wifi_mgr_get_target_ssid(), (int)WiFi.channel(), (int)WiFi.RSSI(),
                          WiFi.localIP().toString().c_str(), AP_SSID, (int)WiFi.channel());
        } else {
            Serial.println("[wifi] STA disconnected");
        }
    }
    udp_out_flush();
    if (staConnected) {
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

uint32_t wifi_mgr_get_fwd_packets(void)
{
    return udpOutPackets;
}

uint16_t wifi_mgr_get_fwd_port(void)
{
    return UDP_PORT_FWD;
}

const char *wifi_mgr_get_ap_ssid(void)
{
    return AP_SSID;
}

int wifi_mgr_get_ap_clients(void)
{
    return apStarted ? (int)WiFi.softAPgetStationNum() : -1;
}
