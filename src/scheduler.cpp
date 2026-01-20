#include "scheduler.h"
#include "storage.h"
#include <time.h>
#include <WiFi.h>

static ScheduleEntry entries[MAX_SCHEDULE_SLOTS];
static size_t entryCount = 0;
static bool scheduleActive = false;
static float currentTarget = NAN;

// Time tracking
static struct tm timeInfo;
static bool timeValid = false;
static char currentTimezone[64] = "UTC0";

void scheduler_init(void) {
    // Load schedule from storage
    entryCount = storage_get_schedule(entries, MAX_SCHEDULE_SLOTS);
    Serial.printf("[Scheduler] Loaded %d entries\n", entryCount);

    // Load and apply timezone from storage
    storage_get_timezone(currentTimezone, sizeof(currentTimezone));

    // Configure NTP
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");
    setenv("TZ", currentTimezone, 1);
    tzset();

    Serial.printf("[Scheduler] Initialized with timezone: %s\n", currentTimezone);
}

void scheduler_loop(void) {
    if (!scheduleActive || entryCount == 0) {
        currentTarget = NAN;
        return;
    }

    // Update time
    if (!getLocalTime(&timeInfo, 100)) {
        timeValid = false;
        return;
    }
    timeValid = true;

    DayOfWeek today = (DayOfWeek)timeInfo.tm_wday;
    uint8_t todayMask = 1 << today;
    int currentMinutes = timeInfo.tm_hour * 60 + timeInfo.tm_min;

    // Find the most recent applicable entry
    int bestMatch = -1;
    int bestMatchTime = -1;

    for (size_t i = 0; i < entryCount; i++) {
        if (!entries[i].enabled) continue;
        if (!(entries[i].dayMask & todayMask)) continue;

        int entryMinutes = entries[i].hour * 60 + entries[i].minute;

        // Entry must be in the past (or now)
        if (entryMinutes <= currentMinutes) {
            if (entryMinutes > bestMatchTime) {
                bestMatch = i;
                bestMatchTime = entryMinutes;
            }
        }
    }

    // If no match today, check yesterday
    if (bestMatch < 0) {
        DayOfWeek yesterday = (DayOfWeek)((today + 6) % 7);
        uint8_t yesterdayMask = 1 << yesterday;

        for (size_t i = 0; i < entryCount; i++) {
            if (!entries[i].enabled) continue;
            if (!(entries[i].dayMask & yesterdayMask)) continue;

            int entryMinutes = entries[i].hour * 60 + entries[i].minute;
            if (entryMinutes > bestMatchTime) {
                bestMatch = i;
                bestMatchTime = entryMinutes;
            }
        }
    }

    if (bestMatch >= 0) {
        ScheduleEntry* entry = &entries[bestMatch];

        if (entry->transition == TRANSITION_RAMP && entry->rampMinutes > 0) {
            // Calculate ramp progress
            int entryMinutes = entry->hour * 60 + entry->minute;
            int elapsed = currentMinutes - entryMinutes;
            if (elapsed < 0) elapsed += 24 * 60;  // Wrapped from yesterday

            float progress = (float)elapsed / entry->rampMinutes;
            if (progress > 1.0f) progress = 1.0f;

            // Find previous target for interpolation
            // For simplicity, assume ramping from current temp
            // A more complete implementation would track the previous setpoint
            currentTarget = entry->targetTemp;  // Simplified
        } else {
            currentTarget = entry->targetTemp;
        }
    } else {
        currentTarget = NAN;
    }
}

bool scheduler_add_entry(const ScheduleEntry* entry) {
    if (entryCount >= MAX_SCHEDULE_SLOTS) {
        return false;
    }

    entries[entryCount++] = *entry;
    storage_set_schedule(entries, entryCount);
    return true;
}

bool scheduler_update_entry(size_t index, const ScheduleEntry* entry) {
    if (index >= entryCount) {
        return false;
    }

    entries[index] = *entry;
    storage_set_schedule(entries, entryCount);
    return true;
}

bool scheduler_remove_entry(size_t index) {
    if (index >= entryCount) {
        return false;
    }

    // Shift entries down
    for (size_t i = index; i < entryCount - 1; i++) {
        entries[i] = entries[i + 1];
    }
    entryCount--;

    storage_set_schedule(entries, entryCount);
    return true;
}

void scheduler_clear_all(void) {
    entryCount = 0;
    storage_set_schedule(entries, 0);
}

size_t scheduler_get_entry_count(void) {
    return entryCount;
}

bool scheduler_get_entry(size_t index, ScheduleEntry* entry) {
    if (index >= entryCount) {
        return false;
    }
    *entry = entries[index];
    return true;
}

void scheduler_get_all_entries(ScheduleEntry* outEntries, size_t* count) {
    *count = entryCount;
    for (size_t i = 0; i < entryCount; i++) {
        outEntries[i] = entries[i];
    }
}

bool scheduler_is_active(void) {
    return scheduleActive;
}

void scheduler_set_active(bool active) {
    scheduleActive = active;
    Serial.printf("[Scheduler] %s\n", active ? "Activated" : "Deactivated");
}

float scheduler_get_current_target(void) {
    return currentTarget;
}

void scheduler_set_time(int hour, int minute, int second, int day, int month, int year) {
    struct tm t = {0};
    t.tm_hour = hour;
    t.tm_min = minute;
    t.tm_sec = second;
    t.tm_mday = day;
    t.tm_mon = month - 1;
    t.tm_year = year - 1900;

    time_t timestamp = mktime(&t);
    struct timeval tv = { .tv_sec = timestamp, .tv_usec = 0 };
    settimeofday(&tv, NULL);

    timeValid = true;
    Serial.printf("[Scheduler] Time set to %04d-%02d-%02d %02d:%02d:%02d\n",
                  year, month, day, hour, minute, second);
}

void scheduler_get_time(int* hour, int* minute, int* second) {
    if (timeValid && getLocalTime(&timeInfo, 100)) {
        if (hour) *hour = timeInfo.tm_hour;
        if (minute) *minute = timeInfo.tm_min;
        if (second) *second = timeInfo.tm_sec;
    } else {
        if (hour) *hour = 0;
        if (minute) *minute = 0;
        if (second) *second = 0;
    }
}

DayOfWeek scheduler_get_day_of_week(void) {
    if (timeValid && getLocalTime(&timeInfo, 100)) {
        return (DayOfWeek)timeInfo.tm_wday;
    }
    return DAY_SUNDAY;
}

bool scheduler_sync_ntp(void) {
    Serial.println("[Scheduler] Syncing time with NTP...");

    // Try to get time from NTP
    if (getLocalTime(&timeInfo, 10000)) {
        timeValid = true;
        Serial.printf("[Scheduler] NTP sync successful: %04d-%02d-%02d %02d:%02d:%02d\n",
                      timeInfo.tm_year + 1900, timeInfo.tm_mon + 1, timeInfo.tm_mday,
                      timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec);
        return true;
    }

    Serial.println("[Scheduler] NTP sync failed");
    return false;
}

void scheduler_set_timezone(const char* tz) {
    strncpy(currentTimezone, tz, sizeof(currentTimezone) - 1);
    currentTimezone[sizeof(currentTimezone) - 1] = '\0';

    // Apply timezone
    setenv("TZ", currentTimezone, 1);
    tzset();

    // Save to storage
    storage_set_timezone(currentTimezone);

    Serial.printf("[Scheduler] Timezone set to: %s\n", currentTimezone);
}

void scheduler_get_timezone(char* tz, size_t maxLen) {
    strncpy(tz, currentTimezone, maxLen - 1);
    tz[maxLen - 1] = '\0';
}
