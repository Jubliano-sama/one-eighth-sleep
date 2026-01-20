#ifndef TEMPERATURE_H
#define TEMPERATURE_H

#include <Arduino.h>

// Initialize temperature sensor(s)
// Returns true if at least one sensor was found
bool temperature_init(void);

// Request a new temperature reading (async)
void temperature_request_reading(void);

// Check if reading is ready
bool temperature_reading_ready(void);

// Get the current temperature in Celsius
// Returns NAN if no valid reading
float temperature_get(void);

// Get the sensor address (for debugging)
void temperature_get_address(uint8_t* address);

// Check if sensor is connected and responding
bool temperature_is_valid(void);

// Get last reading timestamp
unsigned long temperature_last_update(void);

#endif // TEMPERATURE_H
