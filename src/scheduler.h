#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <Arduino.h>
#include "config.h"

// Days of the week
typedef enum {
    DAY_SUNDAY = 0,
    DAY_MONDAY,
    DAY_TUESDAY,
    DAY_WEDNESDAY,
    DAY_THURSDAY,
    DAY_FRIDAY,
    DAY_SATURDAY
} DayOfWeek;

// Transition mode when changing temperature
typedef enum {
    TRANSITION_INSTANT,     // Jump to target immediately
    TRANSITION_RAMP         // Gradually change over time
} TransitionMode;

// Schedule entry
typedef struct {
    bool enabled;           // Is this entry active?
    uint8_t dayMask;        // Bitmask of days (bit 0 = Sunday, etc.)
    uint8_t hour;           // Start hour (0-23)
    uint8_t minute;         // Start minute (0-59)
    float targetTemp;       // Target temperature
    TransitionMode transition;
    uint8_t rampMinutes;    // Duration for ramp transition (0 = instant)
} ScheduleEntry;

// Initialize scheduler
void scheduler_init(void);

// Main scheduler task (call periodically)
void scheduler_loop(void);

// Add/update/remove schedule entries
bool scheduler_add_entry(const ScheduleEntry* entry);
bool scheduler_update_entry(size_t index, const ScheduleEntry* entry);
bool scheduler_remove_entry(size_t index);
void scheduler_clear_all(void);

// Get entries
size_t scheduler_get_entry_count(void);
bool scheduler_get_entry(size_t index, ScheduleEntry* entry);
void scheduler_get_all_entries(ScheduleEntry* entries, size_t* count);

// Check if schedule is active (vs manual mode)
bool scheduler_is_active(void);
void scheduler_set_active(bool active);

// Get current scheduled target (NAN if no active schedule)
float scheduler_get_current_target(void);

// Time management
void scheduler_set_time(int hour, int minute, int second, int day, int month, int year);
void scheduler_get_time(int* hour, int* minute, int* second);
DayOfWeek scheduler_get_day_of_week(void);

// Sync time with NTP
bool scheduler_sync_ntp(void);

// Timezone management (POSIX format)
void scheduler_set_timezone(const char* tz);
void scheduler_get_timezone(char* tz, size_t maxLen);

#endif // SCHEDULER_H
