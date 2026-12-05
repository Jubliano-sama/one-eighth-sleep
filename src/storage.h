#ifndef STORAGE_H
#define STORAGE_H

#include <Arduino.h>
#include "scheduler.h"

// Custom temperature profile
#define MAX_PROFILE_POINTS 12
#define MAX_PROFILES 5
#define PROFILE_NAME_LEN 16

typedef enum {
    PROFILE_MODE_ELAPSED = 0,   // Time points are minutes since sleep start (0-720+)
    PROFILE_MODE_PERCENT = 1    // Time points are % of sleep session (0-100)
} ProfileMode;

typedef struct {
    uint16_t timeValue;   // Minutes since midnight (0-1439) or percentage (0-100)
    float targetTemp;     // Temperature at this point
} ProfilePoint;

typedef struct {
    char name[PROFILE_NAME_LEN]; // Profile name
    bool enabled;
    ProfileMode mode;
    uint8_t pointCount;
    ProfilePoint points[MAX_PROFILE_POINTS];
    uint8_t bedtimeHour;    // For percentage mode
    uint8_t bedtimeMinute;
    uint8_t wakeHour;       // Wake time for percentage calculations
    uint8_t wakeMinute;
} CustomProfile;

struct SleepSettings {
    float target, alarmTarget;
    uint32_t preMinutes;
    uint8_t profileIndex, wakeHour, wakeMinute;
    bool custom, preWarm, alarmEnabled;
};

// A single NVS commit updates both the dialog defaults and the recovery checkpoint.
struct SleepCheckpoint {
    uint32_t version = 2;
    SleepSettings settings{};
    uint32_t startedAt = 0, profileAt = 0, activityAt = 0, warmUntil = 0;
    bool running = false, preWarming = false, occupied = false;
    int32_t profileOffsetSec = 0;
    int8_t warmSteps = 0;
    uint32_t wakeEpoch = 0, shutoffMinutes = UINT32_MAX;
    uint32_t rampStart = 0, rampSeconds = 0;
    float rampFrom = 0;
};

bool storage_load_night(SleepCheckpoint& night);
bool storage_save_night(const SleepCheckpoint& night);

// Initialize NVS storage
void storage_init(void);

// WiFi credentials
void storage_set_wifi_credentials(const char* ssid, const char* password);
void storage_get_wifi_credentials(char* ssid, char* password, size_t maxLen);
void storage_clear_wifi_credentials(void);

// PID settings
bool storage_set_pid_gains(float kp, float ki, float kd);
void storage_get_pid_gains(float* kp, float* ki, float* kd);

// Target temperature
void storage_set_target_temp(float temp);
float storage_get_target_temp(void);

// Operating mode
bool storage_set_mode(uint8_t mode);
uint8_t storage_get_mode(void);

// Schedule (serialized as JSON)
bool storage_set_schedule(const ScheduleEntry* entries, size_t count);
size_t storage_get_schedule(ScheduleEntry* entries, size_t maxCount);

// Thermal alarm
bool storage_set_thermal_alarm(uint8_t hour, uint8_t minute, float targetTemp, bool enabled);
void storage_get_thermal_alarm(uint8_t* hour, uint8_t* minute, float* targetTemp, bool* enabled);

// Timezone (POSIX format, e.g., "CET-1CEST,M3.5.0,M10.5.0/3")
bool storage_set_timezone(const char* tz);
void storage_get_timezone(char* tz, size_t maxLen);

// Custom temperature profiles (supports up to MAX_PROFILES)
bool storage_set_custom_profile(const CustomProfile* profile, uint8_t index);
void storage_get_custom_profile(CustomProfile* profile, uint8_t index);
void storage_set_active_profile_index(uint8_t index);
uint8_t storage_get_active_profile_index(void);

// Pump safety bypass
bool storage_set_pump_safety_bypass(bool bypass);
bool storage_get_pump_safety_bypass(void);

// Peltier polarity swap
bool storage_set_peltier_swapped(bool swapped);
bool storage_get_peltier_swapped(void);

// Factory reset - clear all stored data
bool storage_save_ff_curve(const String& json);
String storage_load_ff_curve();
bool storage_factory_reset(void);

// Pump runoff duration
bool storage_set_pump_runoff_ms(uint32_t ms);
uint32_t storage_get_pump_runoff_ms(void);

// Session auto-shutoff hours
bool storage_set_auto_shutoff_hours(uint8_t hours);
uint8_t storage_get_auto_shutoff_hours(void);

// Alarm timing overrides (ramp & shutoff minutes)
bool storage_set_alarm_timings(uint32_t rampMinutes, uint32_t shutoffMinutes);
void storage_get_alarm_timings(uint32_t* rampMinutes, uint32_t* shutoffMinutes);

// Alarm pin (buzzer) config
bool storage_set_alarm_pin(bool enabled, uint16_t durationSec);
void storage_get_alarm_pin(bool* enabled, uint16_t* durationSec);

// Target temperature limits
bool storage_set_temp_limits(float minTemp, float maxTemp);
void storage_get_temp_limits(float* minTemp, float* maxTemp);

// Safety temperature trip limits
bool storage_set_safety_temp_limits(float minTemp, float maxTemp);
void storage_get_safety_temp_limits(float* minTemp, float* maxTemp);

// Bang-bang to PID switchover threshold (°C)
bool storage_set_switchover(float threshold);
float storage_get_switchover(void);

// Feedforward gains (output-units per °C, separate for heating and cooling)
bool storage_set_feedforward(float heatGain, float coolGain);
void storage_get_feedforward(float* heatGain, float* coolGain);

// Ambient temperature (°C) for feedforward calculation
bool storage_set_ambient(float temp);
float storage_get_ambient(void);

// Integral clamp: max integral contribution as fraction of output range (0-1)
bool storage_set_integral_clamp(float clamp);
float storage_get_integral_clamp(void);

// Body heat offset (°C) added to ambient when bed is occupied
bool storage_set_body_heat(float offset);
float storage_get_body_heat(void);

// Temperature sensor role assignments (stores ROM address per role)
// role: 1=primary, 2=ambient
void storage_clear_sensor_role(uint8_t role);
void storage_set_sensor_role(uint8_t role, const uint8_t* address);
bool storage_get_sensor_role(uint8_t role, uint8_t* address);

#endif // STORAGE_H
