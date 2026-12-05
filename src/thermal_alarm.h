#ifndef THERMAL_ALARM_H
#define THERMAL_ALARM_H

#include <Arduino.h>
#include "config.h"
void thermal_alarm_arm(uint32_t occurrence);

// Thermal alarm configuration
typedef struct {
    bool enabled;
    uint8_t hour;             // Wake hour (0-23)
    uint8_t minute;           // Wake minute (0-59)
    float targetTemp;         // Temperature at wake time
    uint32_t rampMinutes;     // How long before wake to start warming
    uint32_t shutoffMinutes;  // How long after wake time before auto-shutoff
} ThermalAlarmConfig;

// Initialize thermal alarm
void thermal_alarm_init(void);

// Main loop (call periodically)
void thermal_alarm_loop(void);
void thermal_alarm_tick_pin();

// Configure the alarm
bool thermal_alarm_valid(const ThermalAlarmConfig& config);
bool thermal_alarm_set(const ThermalAlarmConfig* config, bool persist = true, uint32_t occurrence = UINT32_MAX);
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

// Snooze the alarm (stop warming, dismiss alarm pin)
void thermal_alarm_snooze(void);

// Update ramp and shutoff timing without resetting alarm state
bool thermal_alarm_set_timings(uint32_t rampMinutes, uint32_t shutoffMinutes);

// Alarm pin configuration (buzzer/vibration at wake time)
bool thermal_alarm_set_pin_config(bool enabled, uint16_t duration, uint8_t snooze);
bool thermal_alarm_is_pin_active(void);

#endif // THERMAL_ALARM_H
