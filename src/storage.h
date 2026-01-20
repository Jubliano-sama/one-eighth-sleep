#ifndef STORAGE_H
#define STORAGE_H

#include <Arduino.h>
#include "scheduler.h"

// Custom temperature profile
#define MAX_PROFILE_POINTS 12
#define MAX_PROFILES 5
#define PROFILE_NAME_LEN 16

typedef enum {
    PROFILE_MODE_HOUR = 0,      // Time points are hours (0-23)
    PROFILE_MODE_PERCENT = 1    // Time points are % of sleep session (0-100)
} ProfileMode;

typedef struct {
    uint8_t timeValue;    // Hour (0-23) or percentage (0-100)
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

// Initialize NVS storage
void storage_init(void);

// WiFi credentials
void storage_set_wifi_credentials(const char* ssid, const char* password);
void storage_get_wifi_credentials(char* ssid, char* password, size_t maxLen);
void storage_clear_wifi_credentials(void);

// PID settings
void storage_set_pid_gains(float kp, float ki, float kd);
void storage_get_pid_gains(float* kp, float* ki, float* kd);

// Target temperature
void storage_set_target_temp(float temp);
float storage_get_target_temp(void);

// Operating mode
void storage_set_mode(uint8_t mode);
uint8_t storage_get_mode(void);

// Schedule (serialized as JSON)
void storage_set_schedule(const ScheduleEntry* entries, size_t count);
size_t storage_get_schedule(ScheduleEntry* entries, size_t maxCount);

// Thermal alarm
void storage_set_thermal_alarm(uint8_t hour, uint8_t minute, float targetTemp, bool enabled);
void storage_get_thermal_alarm(uint8_t* hour, uint8_t* minute, float* targetTemp, bool* enabled);

// Timezone (POSIX format, e.g., "CET-1CEST,M3.5.0,M10.5.0/3")
void storage_set_timezone(const char* tz);
void storage_get_timezone(char* tz, size_t maxLen);

// Custom temperature profiles (supports up to MAX_PROFILES)
void storage_set_custom_profile(const CustomProfile* profile, uint8_t index);
void storage_get_custom_profile(CustomProfile* profile, uint8_t index);
void storage_set_active_profile_index(uint8_t index);
uint8_t storage_get_active_profile_index(void);

// Factory reset - clear all stored data
void storage_factory_reset(void);

#endif // STORAGE_H
