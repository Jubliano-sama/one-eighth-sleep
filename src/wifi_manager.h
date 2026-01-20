#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <Arduino.h>

typedef enum {
    WIFI_STATE_DISCONNECTED,
    WIFI_STATE_AP_MODE,
    WIFI_STATE_CONNECTING,
    WIFI_STATE_CONNECTED
} WiFiState;

// Initialize WiFi manager
void wifi_init(void);

// Main WiFi task (call in loop or from FreeRTOS task)
void wifi_loop(void);

// Check current state
WiFiState wifi_get_state(void);
bool wifi_is_connected(void);

// Get IP address as string
String wifi_get_ip(void);

// Get signal strength (RSSI)
int wifi_get_rssi(void);

// Configure STA credentials
void wifi_set_credentials(const char* ssid, const char* password);
void wifi_get_credentials(char* ssid, char* password, size_t maxLen);

// Force switch to AP mode
void wifi_start_ap(void);

// Try to connect to configured STA
void wifi_connect_sta(void);

// Clear stored credentials and restart in AP mode
void wifi_reset(void);

#endif // WIFI_MANAGER_H
