#include "wifi_manager.h"
#include "config.h"
#include "scheduler.h"
#include "storage.h"
#include "sys_log.h"
#include <WiFi.h>
#include <mutex>
#include <atomic>
static std::recursive_mutex wifiLock;
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <esp_wifi.h>

static DNSServer dnsServer;
static bool dnsRunning = false;

static std::atomic<WiFiState> currentState{WIFI_STATE_DISCONNECTED};
static char storedSSID[64] = "";
static char storedPassword[64] = "";
static unsigned long connectStartTime = 0;
static unsigned long lastReconnectAttempt = 0;
static const unsigned long RECONNECT_INTERVAL = 30000;  // 30 seconds

void wifi_init(void) {
    std::lock_guard<std::recursive_mutex> guard(wifiLock);
    WiFi.mode(WIFI_STA);
    WiFi.setTxPower(WIFI_POWER_19_5dBm);  // Max TX power
    WiFi.setSleep(WIFI_PS_NONE);           // Disable power saving entirely
    // Force 802.11b+g (no n) and 20MHz bandwidth for maximum range
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
    WiFi.setHostname(WIFI_HOSTNAME);

    // Load stored credentials
    storage_get_wifi_credentials(storedSSID, storedPassword, sizeof(storedSSID));

    if (strlen(storedSSID) > 0) {
        sys_log(LOG_INFO, "WiFi: stored credentials for %s", storedSSID);
        wifi_connect_sta();
    } else {
        sys_log(LOG_INFO, "WiFi: no credentials, starting AP");
        wifi_start_ap();
    }
}

static void finish_sta_connection() {
    if (dnsRunning) {
        dnsServer.stop();
        dnsRunning = false;
        MDNS.end();
        WiFi.mode(WIFI_STA);
    }
    currentState = WIFI_STATE_CONNECTED;
    scheduler_start_ntp();
    sys_log(LOG_INFO, "WiFi connected: %s", WiFi.localIP().toString().c_str());

    // Start mDNS (fresh - was ended in wifi_connect_sta or on disconnect)
    if (MDNS.begin(WIFI_HOSTNAME)) {
        MDNS.addService("http", "tcp", HTTP_PORT);
        sys_log(LOG_INFO, "mDNS started: %s.local", WIFI_HOSTNAME);
    } else {
        sys_log(LOG_ERROR, "mDNS failed to start");
    }
}

void wifi_loop(void) {
    std::lock_guard<std::recursive_mutex> guard(wifiLock);
    // Process captive portal DNS requests in AP mode
    if (dnsRunning) {
        dnsServer.processNextRequest();
    }

    switch (currentState) {
        case WIFI_STATE_CONNECTING:
            if (WiFi.status() == WL_CONNECTED) {
                finish_sta_connection();
            } else if (millis() - connectStartTime > WIFI_CONNECT_TIMEOUT_MS) {
                sys_log(LOG_WARN, "WiFi connection timeout, switching to AP");
                wifi_start_ap();
            }
            break;

        case WIFI_STATE_CONNECTED:
            if (WiFi.status() != WL_CONNECTED) {
                sys_log(LOG_WARN, "WiFi connection lost");
                MDNS.end();
                currentState = WIFI_STATE_DISCONNECTED;
            }
            break;

        case WIFI_STATE_DISCONNECTED:
            if (strlen(storedSSID) > 0 &&
                millis() - lastReconnectAttempt > RECONNECT_INTERVAL) {
                sys_log(LOG_INFO, "WiFi reconnecting...");
                wifi_connect_sta();
                lastReconnectAttempt = millis();
            }
            break;

        case WIFI_STATE_AP_MODE:
            if (storedSSID[0] && WiFi.status() == WL_CONNECTED) {
                finish_sta_connection();
            } else if (storedSSID[0] && millis() - lastReconnectAttempt >= WIFI_AP_RETRY_MS) {
                WiFi.mode(WIFI_AP_STA);
                WiFi.begin(storedSSID, storedPassword);
                lastReconnectAttempt = millis();
            }
            break;
    }
}

WiFiState wifi_get_state(void) {
    return currentState;
}

bool wifi_is_connected(void) {
    return currentState == WIFI_STATE_CONNECTED;
}

String wifi_get_ip(void) {
    if (currentState == WIFI_STATE_AP_MODE) {
        return WiFi.softAPIP().toString();
    }
    return WiFi.localIP().toString();
}

int wifi_get_rssi(void) {
    if (currentState == WIFI_STATE_CONNECTED) {
        return WiFi.RSSI();
    }
    return 0;
}

void wifi_set_credentials(const char* ssid, const char* password) {
    std::lock_guard<std::recursive_mutex> guard(wifiLock);
    strncpy(storedSSID, ssid, sizeof(storedSSID) - 1);
    strncpy(storedPassword, password, sizeof(storedPassword) - 1);

    // Save to NVS
    storage_set_wifi_credentials(ssid, password);

    sys_log(LOG_INFO, "WiFi credentials saved for %s", ssid);
}

void wifi_start_ap(void) {
    std::lock_guard<std::recursive_mutex> guard(wifiLock);
    // Clean up mDNS before mode switch
    MDNS.end();

    WiFi.disconnect();
    WiFi.mode(WIFI_AP);

    // Configure AP network
    IPAddress apIP(192, 168, 4, 1);
    IPAddress gateway(192, 168, 4, 1);
    IPAddress subnet(255, 255, 255, 0);
    WiFi.softAPConfig(apIP, gateway, subnet);

    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);

    // Max range settings for AP mode
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    WiFi.setSleep(WIFI_PS_NONE);
    esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G);
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);

    // Start captive portal DNS - redirect all domains to our IP
    // This makes phones recognize the network and route traffic to us
    dnsServer.start(53, "*", apIP);
    dnsRunning = true;

    lastReconnectAttempt = millis();
    currentState = WIFI_STATE_AP_MODE;

    sys_log(LOG_INFO, "WiFi AP started: %s", WIFI_AP_SSID);
    sys_log(LOG_INFO, "WiFi AP IP: %s", WiFi.softAPIP().toString().c_str());

    // Start mDNS in AP mode too
    if (MDNS.begin(WIFI_HOSTNAME)) {
        MDNS.addService("http", "tcp", HTTP_PORT);
    }
}

void wifi_connect_sta(void) {
    std::lock_guard<std::recursive_mutex> guard(wifiLock);
    if (strlen(storedSSID) == 0) {
        sys_log(LOG_WARN, "WiFi: no SSID configured");
        return;
    }

    // Clean up mDNS before mode switch
    MDNS.end();

    // Stop captive portal DNS if it was running
    if (dnsRunning) {
        dnsServer.stop();
        dnsRunning = false;
    }

    WiFi.disconnect();
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(WIFI_HOSTNAME);
    WiFi.begin(storedSSID, storedPassword);

    currentState = WIFI_STATE_CONNECTING;
    connectStartTime = millis();

    sys_log(LOG_INFO, "WiFi connecting to: %s", storedSSID);
}

void wifi_reset(void) {
    std::lock_guard<std::recursive_mutex> guard(wifiLock);
    storedSSID[0] = '\0';
    storedPassword[0] = '\0';

    storage_clear_wifi_credentials();

    sys_log(LOG_INFO, "WiFi credentials cleared, AP mode");
    wifi_start_ap();
}
