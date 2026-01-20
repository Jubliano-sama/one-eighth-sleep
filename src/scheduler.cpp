#include "scheduler.h"
#include "storage.h"
#include <time.h>
#include <WiFi.h>

static ScheduleEntry entries[MAX_SCHEDULE_SLOTS];
static size_t entryCount = 0;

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
    // Update time from system
    if (!getLocalTime(&timeInfo, 100)) {
        timeValid = false;
        return;
    }
    timeValid = true;
}

bool scheduler_add_entry(const ScheduleEntry* entry) {
    if (entryCount >= MAX_SCHEDULE_SLOTS) {
        return false;
    }

    entries[entryCount++] = *entry;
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
