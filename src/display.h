#ifndef DISPLAY_H
#define DISPLAY_H

#include <Arduino.h>

// Initialize the OLED display
// Returns true if display was found
bool display_init(void);

// Update the display with current status
void display_update(void);

// Show a message on the display
void display_message(const char* line1, const char* line2 = nullptr);

// Show boot screen
void display_boot_screen(void);

// Show WiFi setup screen
void display_wifi_setup(const char* ssid, const char* ip);

// Check if display is available
bool display_is_available(void);

#endif // DISPLAY_H
