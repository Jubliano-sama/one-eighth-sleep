#ifndef THERMAL_ALARM_H
#define THERMAL_ALARM_H

#include <Arduino.h>

// Thermal alarm configuration
typedef struct {
    bool enabled;
    uint8_t hour;           // Wake hour (0-23)
    uint8_t minute;         // Wake minute (0-59)
    float targetTemp;       // Temperature at wake time
    uint8_t rampMinutes;    // How long before wake to start warming
} ThermalAlarmConfig;

// Initialize thermal alarm
void thermal_alarm_init(void);

// Main loop (call periodically)
void thermal_alarm_loop(void);

// Configure the alarm
void thermal_alarm_set(const ThermalAlarmConfig* config);
void thermal_alarm_get(ThermalAlarmConfig* config);

// Enable/disable
void thermal_alarm_enable(bool enable);
bool thermal_alarm_is_enabled(void);

// Check if alarm is currently active (ramping)
bool thermal_alarm_is_active(void);

// Get current target from thermal alarm (NAN if not active)
float thermal_alarm_get_target(void);

// Check if alarm has completed and system should auto-shutoff
bool thermal_alarm_should_shutoff(void);

// Snooze the alarm (stop warming, resume schedule)
void thermal_alarm_snooze(void);

#endif // THERMAL_ALARM_H
