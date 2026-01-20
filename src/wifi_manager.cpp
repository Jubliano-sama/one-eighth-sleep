#include "wifi_manager.h"
#include "config.h"
#include "storage.h"
#include <WiFi.h>
#include <ESPmDNS.h>

static WiFiState currentState = WIFI_STATE_DISCONNECTED;
static char storedSSID[64] = "";
static char storedPassword[64] = "";
static unsigned long connectStartTime = 0;
static unsigned long lastReconnectAttempt = 0;
static const unsigned long RECONNECT_INTERVAL = 30000;  // 30 seconds

void wifi_init(void) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(WIFI_HOSTNAME);

    // Load stored credentials
    storage_get_wifi_credentials(storedSSID, storedPassword, sizeof(storedSSID));

    if (strlen(storedSSID) > 0) {
        Serial.printf("[WiFi] Found stored credentials for: %s\n", storedSSID);
        wifi_connect_sta();
    } else {
        Serial.println("[WiFi] No stored credentials, starting AP mode");
        wifi_start_ap();
    }
}

void wifi_loop(void) {
    switch (currentState) {
        case WIFI_STATE_CONNECTING:
            if (WiFi.status() == WL_CONNECTED) {
                currentState = WIFI_STATE_CONNECTED;
                Serial.printf("[WiFi] Connected! IP: %s\n", WiFi.localIP().toString().c_str());

                // Start mDNS
                if (MDNS.begin(WIFI_HOSTNAME)) {
                    MDNS.addService("http", "tcp", HTTP_PORT);
                    Serial.printf("[WiFi] mDNS started: %s.local\n", WIFI_HOSTNAME);
                }
            } else if (millis() - connectStartTime > WIFI_CONNECT_TIMEOUT_MS) {
                Serial.println("[WiFi] Connection timeout, switching to AP mode");
                wifi_start_ap();
            }
            break;

        case WIFI_STATE_CONNECTED:
            if (WiFi.status() != WL_CONNECTED) {
                Serial.println("[WiFi] Connection lost");
                currentState = WIFI_STATE_DISCONNECTED;
            }
            break;

        case WIFI_STATE_DISCONNECTED:
            if (strlen(storedSSID) > 0 &&
                millis() - lastReconnectAttempt > RECONNECT_INTERVAL) {
                Serial.println("[WiFi] Attempting reconnection...");
                wifi_connect_sta();
                lastReconnectAttempt = millis();
            }
            break;

        case WIFI_STATE_AP_MODE:
            // Nothing to do, AP is running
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
    strncpy(storedSSID, ssid, sizeof(storedSSID) - 1);
    strncpy(storedPassword, password, sizeof(storedPassword) - 1);

    // Save to NVS
    storage_set_wifi_credentials(ssid, password);

    Serial.printf("[WiFi] Credentials saved for: %s\n", ssid);
}

void wifi_get_credentials(char* ssid, char* password, size_t maxLen) {
    strncpy(ssid, storedSSID, maxLen - 1);
    strncpy(password, storedPassword, maxLen - 1);
}

void wifi_start_ap(void) {
    WiFi.disconnect();
    WiFi.mode(WIFI_AP);

    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);

    currentState = WIFI_STATE_AP_MODE;

    Serial.printf("[WiFi] AP started: %s\n", WIFI_AP_SSID);
    Serial.printf("[WiFi] AP IP: %s\n", WiFi.softAPIP().toString().c_str());

    // Start mDNS in AP mode too
    if (MDNS.begin(WIFI_HOSTNAME)) {
        MDNS.addService("http", "tcp", HTTP_PORT);
    }
}

void wifi_connect_sta(void) {
    if (strlen(storedSSID) == 0) {
        Serial.println("[WiFi] No SSID configured");
        return;
    }

    WiFi.disconnect();
    WiFi.mode(WIFI_STA);
    WiFi.begin(storedSSID, storedPassword);

    currentState = WIFI_STATE_CONNECTING;
    connectStartTime = millis();

    Serial.printf("[WiFi] Connecting to: %s\n", storedSSID);
}

void wifi_reset(void) {
    storedSSID[0] = '\0';
    storedPassword[0] = '\0';

    storage_clear_wifi_credentials();

    Serial.println("[WiFi] Credentials cleared, restarting in AP mode");
    wifi_start_ap();
}
