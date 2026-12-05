#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <Arduino.h>
#include "config.h"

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
bool scheduler_replace_all(const ScheduleEntry* replacement, size_t count);
bool scheduler_add_entry(const ScheduleEntry* entry);
void scheduler_clear_all(void);

// Get entries
size_t scheduler_get_entry_count(void);
bool scheduler_get_entry(size_t index, ScheduleEntry* entry);

// Time management (used by other modules)
void scheduler_get_time(int* hour, int* minute, int* second);

uint32_t scheduler_wake_epoch(time_t start, uint8_t hour, uint8_t minute, uint32_t afterMinutes);
void scheduler_start_ntp();
bool scheduler_is_time_valid(void);

// Timezone management (POSIX format)
bool scheduler_set_timezone(const char* tz);
void scheduler_get_timezone(char* tz, size_t maxLen);

#endif // SCHEDULER_H
