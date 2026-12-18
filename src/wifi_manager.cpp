#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <nvs.h>
#include <stdio.h>
#include <string.h>
#include "wifi_manager.h"
// Fase 14 (P2-17): prototipos compartidos (esp32_udp_telemetry_push,
// esp32_tcp_*, cliMode...) en include/esp32_glue.h (antes: extern local).
#include "esp32_glue.h"

#define ELRS_SSID "ExpressLRS TX Backpack 0D213D"
#define ELRS_PASS "expresslrs"

#define MLRS_SSID "mLRS-4054 AP UDP"
#define MLRS_PASS ""

// UDP_PORT_ELRS / UDP_PORT_MLRS: en wifi_manager.h (Fase 14, P2-18).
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
static bool apWanted = true;
#if defined(GUITION_JC4880P443)
static const wifi_power_t txLevels[] = { WIFI_POWER_8_5dBm, WIFI_POWER_11dBm, WIFI_POWER_13dBm,
                                         WIFI_POWER_15dBm, WIFI_POWER_17dBm, WIFI_POWER_19_5dBm };
static const uint8_t txLevelsDbm10[] = { 85, 110, 130, 150, 170, 195 };
static uint8_t txIdx = 0; // 8.5 dBm default on P4 + C6
#else
static const wifi_power_t txLevels[] = { WIFI_POWER_19_5dBm, WIFI_POWER_8_5dBm, WIFI_POWER_11dBm,
                                         WIFI_POWER_13dBm, WIFI_POWER_15dBm, WIFI_POWER_17dBm };
static const uint8_t txLevelsDbm10[] = { 195, 85, 110, 130, 150, 170 };
static uint8_t txIdx = 0; // default (max) on T-HMI
#endif
static volatile uint32_t staDisconnects = 0;
static volatile uint8_t staLastReason = 0;

static void wifi_event_handler(WiFiEvent_t event, WiFiEventInfo_t info)
{
    switch (event) {
        case ARDUINO_EVENT_WIFI_STA_DISCONNECTED: {
            staDisconnects++;
            staLastReason = info.wifi_sta_disconnected.reason;
            // Keep the USB console (shared with the CLI) quiet: no logs in CLI
            // mode, and while searching for the link AP log at most every 30 s
            static uint32_t lastLogMs = 0;
            bool wasLinked = staWasConnected;
            if (cliMode || (!wasLinked && (millis() - lastLogMs) < 30000)) break;
            lastLogMs = millis();
            Serial.printf("[wifi] STA lost: reason=%u (%s) rssi=%d t=%lus n=%lu\n",
                          (unsigned)info.wifi_sta_disconnected.reason,
                          WiFi.disconnectReasonName((wifi_err_reason_t)info.wifi_sta_disconnected.reason),
                          (int)info.wifi_sta_disconnected.rssi,
                          (unsigned long)(millis() / 1000), (unsigned long)staDisconnects);
            break;
        }
        case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
            Serial.printf("[wifi] AP client joined (%d)\n", (int)WiFi.softAPgetStationNum());
            break;
        case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED:
            Serial.printf("[wifi] AP client left (%d)\n", (int)WiFi.softAPgetStationNum());
            break;
        default:
            break;
    }
}

static wifi_target_t currentTarget = WIFI_TARGET_ELRS;
static char customSsid[33] = "";
static char customPass[65] = "";
static wifi_scan_item_t scanResults[WIFI_SCAN_MAX];
static int scanCount = 0;
static bool scanInProgress = false;

static void wifi_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi_cfg", NVS_READONLY, &h) != ESP_OK) return;
    uint8_t tgt = 0;
    if (nvs_get_u8(h, "target", &tgt) == ESP_OK && tgt <= WIFI_TARGET_CUSTOM) {
        currentTarget = (wifi_target_t)tgt;
    }
    size_t slen = sizeof(customSsid);
    if (nvs_get_str(h, "ssid", customSsid, &slen) != ESP_OK) {
        customSsid[0] = '\0';
    }
    size_t plen = sizeof(customPass);
    if (nvs_get_str(h, "pass", customPass, &plen) != ESP_OK) {
        customPass[0] = '\0';
    }
    nvs_close(h);
    if (currentTarget == WIFI_TARGET_CUSTOM && customSsid[0] == '\0') {
        currentTarget = WIFI_TARGET_ELRS;
    }
}

static void wifi_nvs_save(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi_cfg", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "target", (uint8_t)currentTarget);
    nvs_set_str(h, "ssid", customSsid);
    nvs_set_str(h, "pass", customPass);
    nvs_commit(h);
    nvs_close(h);
}

static WiFiUDP udpElrs;
static WiFiUDP udpMlrs;
static bool udpStarted = false;
static uint32_t udpPacketCount = 0;
static uint32_t lastReconnectAttemptMs = 0;
static bool wifiStarted = false;

// Backoff exponencial de reintento del STA (informe forense
// docs/forense-wdt-celeste.md §6.3): con un AP objetivo inexistente
// (NO_AP_FOUND cíclico), el reintento fijo de 15 s mantenía presión de
// fondo continua sobre el planificador (clase de fallo esp-idf#18743:
// starvation de loopTask → Task WDT). Secuencia 15 s → 30 s → 60 s (tope);
// se reinicia al conectar o en cualquier reconexión iniciada por el
// usuario (cambio de objetivo / custom / CLI), que sí debe reaccionar rápido.
#define STA_RETRY_BASE_MS 15000
#define STA_RETRY_MAX_MS  60000
static uint32_t staRetryBackoffMs = STA_RETRY_BASE_MS;

static WiFiUDP udpOut;

// ---------------------------------------------------------------------------
// Wi-Fi CLI: TCP server on port 23 (own AP and link network). Bytes are merged
// into the tracker port (UART1) like USB-C, so "RRR" + CLI commands and the
// u360gts-configurator work over Wi-Fi.
// ---------------------------------------------------------------------------
#define TCP_CLI_PORT 23
static WiFiServer tcpCliServer(TCP_CLI_PORT);
static WiFiClient tcpCli;
static bool tcpServerStarted = false;
static uint8_t tcpRx[512];
static volatile uint16_t tcpRxHead = 0, tcpRxTail = 0;
static uint8_t tcpTx[1024];
static uint16_t tcpTxLen = 0;

extern "C" uint8_t esp32_tcp_available(void)
{
    uint16_t n = (uint16_t)((tcpRxHead - tcpRxTail) & (sizeof(tcpRx) - 1));
    return n > 255 ? 255 : (uint8_t)n;
}

extern "C" uint8_t esp32_tcp_read(void)
{
    if (tcpRxHead == tcpRxTail) return 0;
    uint8_t c = tcpRx[tcpRxTail];
    tcpRxTail = (uint16_t)((tcpRxTail + 1) & (sizeof(tcpRx) - 1));
    return c;
}

extern "C" void esp32_tcp_write(uint8_t ch)
{
    if (!tcpCli || !tcpCli.connected()) return;
    if (tcpTxLen >= sizeof(tcpTx)) {
        // Long CLI output (set / dump): flush synchronously, never drop bytes
        tcpCli.write(tcpTx, tcpTxLen);
        tcpTxLen = 0;
    }
    tcpTx[tcpTxLen++] = ch;
}

static void tcp_cli_loop(void)
{
    if (!tcpServerStarted) {
        tcpCliServer.begin();
        tcpCliServer.setNoDelay(true);
        tcpServerStarted = true;
    }
    WiFiClient incoming = tcpCliServer.accept();
    if (incoming) {
        if (tcpCli && tcpCli.connected()) tcpCli.stop(); // newest client wins
        tcpCli = incoming;
        tcpCli.setNoDelay(true);
        tcpRxHead = tcpRxTail = 0;
        tcpTxLen = 0;
        Serial.printf("[wifi] CLI client %s\n", tcpCli.remoteIP().toString().c_str());
    }
    if (!tcpCli) return;
    if (!tcpCli.connected()) { tcpCli.stop(); tcpTxLen = 0; return; }
    while (tcpCli.available()) {
        uint16_t next = (uint16_t)((tcpRxHead + 1) & (sizeof(tcpRx) - 1));
        if (next == tcpRxTail) break;
        tcpRx[tcpRxHead] = (uint8_t)tcpCli.read();
        tcpRxHead = next;
    }
    if (tcpTxLen) {
        tcpCli.write(tcpTx, tcpTxLen);
        tcpTxLen = 0;
    }
}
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
    // Only to our own AP (u360gts-xxx). Never broadcast back into the link
    // network (ELRS backpack / mLRS): the GCS can already get the telemetry
    // there directly, and the backpack would relay our MAVLink up the link.
    if (apStarted && WiFi.softAPgetStationNum() > 0) {
        udp_send(AP_BCAST);
        sent = true;
    }
    udpOutLen = 0;
    if (sent) udpOutPackets++;
}

void wifi_mgr_init(void)
{
    wifi_nvs_load();
    wifiStarted = false;
    wifi_mgr_reconnect();
}

// Fase 14 (P2-21): la selección ELRS/mLRS/Custom centralizada en un único punto.
static void wifi_begin_current_target(void)
{
    if (currentTarget == WIFI_TARGET_ELRS) {
        WiFi.begin(ELRS_SSID, ELRS_PASS);
    } else if (currentTarget == WIFI_TARGET_MLRS) {
        WiFi.begin(MLRS_SSID, MLRS_PASS);
    } else if (customSsid[0] != '\0') {
        if (customPass[0] != '\0') {
            WiFi.begin(customSsid, customPass);
        } else {
            WiFi.begin(customSsid);
        }
    }
}

void wifi_mgr_reconnect(void)
{
    if (!wifiStarted) {
        WiFi.onEvent(wifi_event_handler);
        WiFi.mode(apWanted ? WIFI_AP_STA : WIFI_STA);
#if !defined(GUITION_JC4880P443)
        WiFi.setSleep(false);
#endif
        WiFi.setTxPower(txLevels[txIdx]);
        WiFi.setAutoReconnect(false); // manual spaced retries so STA scans don't starve SoftAP
        if (apWanted) {
            WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
            apStarted = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
            Serial.printf("[wifi] AP %s %s (%s)\n", AP_SSID, apStarted ? "UP" : "FAILED",
                          WiFi.softAPIP().toString().c_str());
        }
        wifiStarted = true;
    } else {
        WiFi.disconnect(false);
        delay(50);
    }
    wifi_begin_current_target();
    lastReconnectAttemptMs = millis();
    staRetryBackoffMs = STA_RETRY_BASE_MS; // reconexión iniciada por el usuario: reintento inmediato y backoff a cero
}

void wifi_mgr_set_target(wifi_target_t target)
{
    currentTarget = target;
    wifi_nvs_save();
    wifi_mgr_reconnect();
}

void wifi_mgr_connect_custom(const char *ssid, const char *pass)
{
    if (!ssid || ssid[0] == '\0') return;
    snprintf(customSsid, sizeof(customSsid), "%s", ssid);
    snprintf(customPass, sizeof(customPass), "%s", pass ? pass : "");
    currentTarget = WIFI_TARGET_CUSTOM;
    wifi_nvs_save();
    Serial.printf("[wifi] Custom target set: %s (pass=%s)\n",
                  customSsid, customPass[0] ? "***" : "OPEN");
    wifi_mgr_reconnect();
}

void wifi_mgr_start_scan(void)
{
    if (!wifiStarted) return;
    WiFi.scanDelete();
    scanCount = 0;
    scanInProgress = true;
    int r = WiFi.scanNetworks(true /* async */, false /* show_hidden */);
    if (r == WIFI_SCAN_FAILED) {
        scanInProgress = false;
        Serial.println("[wifi] Async scan failed to start");
    } else {
        Serial.println("[wifi] Async scan started");
    }
}

bool wifi_mgr_is_scanning(void)
{
    return scanInProgress;
}

int wifi_mgr_get_scan_count(void)
{
    return scanCount;
}

bool wifi_mgr_get_scan_item(int idx, wifi_scan_item_t *out)
{
    if (!out || idx < 0 || idx >= scanCount) return false;
    *out = scanResults[idx];
    return true;
}

static void wifi_poll_scan(void)
{
    if (!scanInProgress) return;
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) return;

    scanCount = 0;
    if (n > 0) {
        for (int i = 0; i < n; i++) {
            String s = WiFi.SSID(i);
            if (s.length() == 0) continue;
            int32_t rssi = WiFi.RSSI(i);
            bool isOpen = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);

            // Deduplicate SSIDs (keep strongest RSSI)
            int dup = -1;
            for (int j = 0; j < scanCount; j++) {
                if (strcmp(scanResults[j].ssid, s.c_str()) == 0) {
                    dup = j;
                    break;
                }
            }
            if (dup >= 0) {
                if (rssi > scanResults[dup].rssi) {
                    scanResults[dup].rssi = rssi;
                    scanResults[dup].open = isOpen;
                }
                continue;
            }
            if (scanCount < WIFI_SCAN_MAX) {
                snprintf(scanResults[scanCount].ssid, sizeof(scanResults[scanCount].ssid), "%s", s.c_str());
                scanResults[scanCount].rssi = rssi;
                scanResults[scanCount].open = isOpen;
                scanCount++;
            } else {
                // Replace weakest entry if stronger
                int worst = 0;
                for (int j = 1; j < scanCount; j++) {
                    if (scanResults[j].rssi < scanResults[worst].rssi) worst = j;
                }
                if (rssi > scanResults[worst].rssi) {
                    snprintf(scanResults[worst].ssid, sizeof(scanResults[worst].ssid), "%s", s.c_str());
                    scanResults[worst].rssi = rssi;
                    scanResults[worst].open = isOpen;
                }
            }
        }
        // Sort strongest RSSI first
        for (int i = 0; i < scanCount - 1; i++) {
            for (int j = i + 1; j < scanCount; j++) {
                if (scanResults[j].rssi > scanResults[i].rssi) {
                    wifi_scan_item_t tmp = scanResults[i];
                    scanResults[i] = scanResults[j];
                    scanResults[j] = tmp;
                }
            }
        }
    }
    WiFi.scanDelete();
    scanInProgress = false;
    Serial.printf("[wifi] Scan complete: %d unique networks\n", scanCount);
}

wifi_target_t wifi_mgr_get_target(void)
{
    return currentTarget;
}

static uint32_t lastLoopMs = 0;

// Fase 14 (P2-21): el drenaje de un WiFiUDP hacia el ring de telemetría
// estaba duplicado para udpElrs y udpMlrs (misma lógica, distinto objeto).
static void pump_udp(WiFiUDP &udp, uint32_t &count)
{
    uint8_t buf[256];
    int sz;
    while ((sz = udp.parsePacket()) > 0) {
        while (udp.available()) {
            int n = udp.read(buf, sizeof(buf));
            if (n > 0) {
                esp32_udp_telemetry_push(buf, (size_t)n);
            }
        }
        count++;
    }
}

void wifi_mgr_loop(void)
{
    if (!wifiStarted) return;

    uint32_t now = millis();
    tcp_cli_loop();
    wifi_poll_scan();
    bool staConnected = (WiFi.status() == WL_CONNECTED);
    if (staConnected != staWasConnected) {
        staWasConnected = staConnected;
        if (staConnected) {
            Serial.printf("[wifi] STA connected to %s ch=%d rssi=%d ip=%s | AP %s ch=%d\n",
                          wifi_mgr_get_target_ssid(), (int)WiFi.channel(), (int)WiFi.RSSI(),
                          WiFi.localIP().toString().c_str(), AP_SSID, (int)WiFi.channel());
            staRetryBackoffMs = STA_RETRY_BASE_MS; // conexión lograda: backoff a cero
        } else {
            // Al perder el enlace no se recorta la espera: el siguiente reintento
            // respeta el backoff vigente (antes se forzaba a ~3 s, lo que anularía
            // el backoff y mantendría presión de fondo continua sobre el scheduler).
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
        pump_udp(udpElrs, udpPacketCount);
        pump_udp(udpMlrs, udpPacketCount);
    } else if (now - lastLoopMs >= 100) {
        lastLoopMs = now;
        // Pause STA scanning while in CLI mode, while a manual scan runs, or while a Wi-Fi CLI client is connected.
        // Retries are spaced by the exponential backoff (15 s → 30 s → 60 s cap),
        // leaving the SoftAP channel quiet between attempts; it resets on connect.
        if (!scanInProgress && !cliMode && !(tcpCli && tcpCli.connected()) &&
            (now - lastReconnectAttemptMs >= staRetryBackoffMs)) {
            wifi_begin_current_target();
            lastReconnectAttemptMs = now;
            staRetryBackoffMs = (staRetryBackoffMs < STA_RETRY_MAX_MS / 2)
                                    ? staRetryBackoffMs * 2
                                    : STA_RETRY_MAX_MS;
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
    if (currentTarget == WIFI_TARGET_ELRS) return ELRS_SSID;
    if (currentTarget == WIFI_TARGET_MLRS) return MLRS_SSID;
    return customSsid[0] ? customSsid : "(SIN RED)";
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

bool wifi_mgr_get_ap_enabled(void)
{
    return apWanted;
}

void wifi_mgr_set_ap_enabled(bool en)
{
    apWanted = en;
    if (!wifiStarted) return;
    if (en && !apStarted) {
        WiFi.mode(WIFI_AP_STA);
        WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
        apStarted = WiFi.softAP(AP_SSID, AP_PASS, WiFi.channel() ? WiFi.channel() : 1, 0, 4);
        WiFi.setTxPower(txLevels[txIdx]);
        Serial.printf("[wifi] AP %s %s\n", AP_SSID, apStarted ? "UP" : "FAILED");
    } else if (!en && apStarted) {
        WiFi.softAPdisconnect(false);
        WiFi.mode(WIFI_STA);
        WiFi.setTxPower(txLevels[txIdx]);
        apStarted = false;
        Serial.printf("[wifi] AP %s OFF\n", AP_SSID);
    }
}

float wifi_mgr_get_txpower_dbm(void)
{
    return txLevelsDbm10[txIdx] / 10.0f;
}

float wifi_mgr_cycle_txpower(void)
{
    txIdx = (uint8_t)((txIdx + 1) % (sizeof(txLevelsDbm10) / sizeof(txLevelsDbm10[0])));
    if (wifiStarted) WiFi.setTxPower(txLevels[txIdx]);
    Serial.printf("[wifi] TX power %.1f dBm\n", txLevelsDbm10[txIdx] / 10.0f);
    return wifi_mgr_get_txpower_dbm();
}

uint32_t wifi_mgr_get_sta_drops(void)
{
    return staDisconnects;
}

uint8_t wifi_mgr_get_sta_last_reason(void)
{
    return staLastReason;
}

uint16_t wifi_mgr_get_cli_port(void)
{
    return TCP_CLI_PORT;
}

bool wifi_mgr_cli_client_connected(void)
{
    return tcpCli && tcpCli.connected();
}
