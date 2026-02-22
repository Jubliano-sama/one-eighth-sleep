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

#endif // DISPLAY_H
