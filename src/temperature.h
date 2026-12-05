#ifndef TEMPERATURE_H
#define TEMPERATURE_H

#include <Arduino.h>

#define MAX_TEMP_SENSORS 4

// Sensor roles
typedef enum {
    SENSOR_ROLE_NONE = 0,    // Not assigned
    SENSOR_ROLE_PRIMARY = 1, // Water/control sensor (used by PID)
    SENSOR_ROLE_AMBIENT = 2  // Room ambient sensor (feeds feedforward)
} SensorRole;

// Sensor info (for UI enumeration)
typedef struct {
    uint8_t address[8];      // OneWire ROM address
    float temperature;       // Last reading
    SensorRole role;         // Assigned role
    bool connected;          // Currently responding
} SensorInfo;

// Initialize temperature sensor(s)
// Returns true if at least one sensor was found
bool temperature_init(void);

// Request a new temperature reading (async - all sensors at once)
void temperature_request_reading(void);

// Read all sensors after conversion. Call ~800ms after request.
void temperature_read_all(void);

// Get the primary (control) sensor temperature
// Returns NAN if no primary sensor or invalid reading
float temperature_get(void);

// Returns NAN for a missing reading or a sample older than five seconds.
float temperature_get_cached(void);

// Get the ambient sensor temperature
// Returns NAN if no ambient sensor assigned
float temperature_get_ambient(void);

// Get number of discovered sensors
uint8_t temperature_get_sensor_count(void);

// Get info for a specific sensor by index
bool temperature_get_sensor_info(uint8_t index, SensorInfo* info);

// Assign a role to a sensor by its ROM address (hex string "28:FF:...")
// Clears the role from any other sensor that had it.
void temperature_set_role(const uint8_t* address, SensorRole role);

// Format a sensor address as "28:FF:AA:BB:CC:DD:EE:FF"
void temperature_format_address(const uint8_t* address, char* buf, size_t bufLen);

#endif // TEMPERATURE_H
