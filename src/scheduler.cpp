#include "scheduler.h"
#include "storage.h"
#include "pid.h"
#include "sys_log.h"
#include <time.h>
#include <mutex>
#include <WiFi.h>
#include "sleep_session.h"

static std::mutex scheduleLock;
static ScheduleEntry entries[MAX_SCHEDULE_SLOTS];
static size_t entryCount = 0;

static char currentTimezone[64] = "UTC0";

void scheduler_init(void) {
    // Load schedule from storage
    entryCount = storage_get_schedule(entries, MAX_SCHEDULE_SLOTS);
    sys_log(LOG_INFO, "Scheduler: loaded %d entries", entryCount);

    // Load and apply timezone from storage
    storage_get_timezone(currentTimezone, sizeof(currentTimezone));

    setenv("TZ", currentTimezone, 1);
    tzset();

    sys_log(LOG_INFO, "Scheduler: timezone %s", currentTimezone);
}

// Use the first occurrence of a repeated minute and the first valid minute after a gap.
static time_t occurrence(tm date, int dayOffset, int hour, int minute) {
    date.tm_mday += dayOffset;
    date.tm_hour = hour;
    date.tm_min = minute;
    date.tm_sec = 0;
    time_t earliest = 0, afterGap = 0;
    for (int dst : {0, 1}) {
        tm local = date;
        local.tm_isdst = dst;
        time_t instant = mktime(&local);
        if (instant < 0 || !localtime_r(&instant, &local)) continue;
        int difference = (local.tm_hour - hour) * 60 + local.tm_min - minute;
        if (!difference && (!earliest || instant < earliest)) earliest = instant;
        if (difference > 0) afterGap = instant;
    }
    if (earliest || !afterGap) return earliest;
    tm previous{}, end{};
    localtime_r(&afterGap, &end);
    for (;;) {
        time_t before = afterGap - 60;
        localtime_r(&before, &previous);
        if (previous.tm_yday != end.tm_yday || previous.tm_hour * 60 + previous.tm_min < hour * 60 + minute) return afterGap;
        afterGap = before;
    }
}

uint32_t scheduler_wake_epoch(time_t start, uint8_t hour, uint8_t minute, uint32_t afterMinutes) {
    if (!start) return 0;
    std::lock_guard<std::mutex> guard(scheduleLock);
    tm date{};
    localtime_r(&start, &date);
    for (int day = -1; day <= 1; ++day) {
        time_t wake = occurrence(date, day, hour, minute);
        if (wake >= start || start - wake < int64_t(afterMinutes) * 60) return wake;
    }
    return 0;
}

void scheduler_start_ntp() {
    std::lock_guard<std::mutex> guard(scheduleLock);
    configTzTime(currentTimezone, "pool.ntp.org", "time.nist.gov");
}

void scheduler_loop(void) {
    time_t now = time(nullptr);
    if (now <= 1700000000) return;
    static time_t lastCheck;
    ScheduleEntry selected{};
    time_t latest = 0;
    {
        std::lock_guard<std::mutex> guard(scheduleLock);
        tm local{};
        localtime_r(&now, &local);
        time_t since = lastCheck && lastCheck <= now ? lastCheck : now - local.tm_sec - 1;
        tm previous{};
        localtime_r(&since, &previous);
        int days = (previous.tm_year == local.tm_year) ? local.tm_yday - previous.tm_yday : 7;
        for (int day = 0; day <= std::min(days, 7); ++day) {
            uint8_t mask = 1U << ((local.tm_wday - day + 7) % 7);
            for (size_t i = 0; i < entryCount; ++i) {
                const auto& entry = entries[i];
                if (!entry.enabled || !(entry.dayMask & mask)) continue;
                time_t start = occurrence(local, -day, entry.hour, entry.minute);
                if (start > since && start > latest && start <= now) {
                    selected = entry;
                    latest = start;
                }
            }
        }
        lastCheck = now;
    }
    if (latest) sleep_schedule_transition(selected, latest);
}

bool scheduler_replace_all(const ScheduleEntry* replacement, size_t count) {
    if (count > MAX_SCHEDULE_SLOTS || (!replacement && count)) return false;
    for (size_t i = 0; i < count; ++i) {
        const auto& entry = replacement[i];
        if (entry.hour > 23 || entry.minute > 59 || !isfinite(entry.targetTemp) ||
            entry.dayMask > 127 || (entry.transition != TRANSITION_INSTANT &&
                                    entry.transition != TRANSITION_RAMP)) return false;
    }
    std::lock_guard<std::mutex> guard(scheduleLock);
    if (!storage_set_schedule(replacement, count)) return false;
    if (count) memcpy(entries, replacement, count * sizeof(*entries));
    entryCount = count;
    return true;
}

bool scheduler_add_entry(const ScheduleEntry* entry) {
    std::lock_guard<std::mutex> guard(scheduleLock);
    if (entryCount >= MAX_SCHEDULE_SLOTS) {
        return false;
    }

    entries[entryCount++] = *entry;
    storage_set_schedule(entries, entryCount);
    return true;
}

void scheduler_clear_all(void) {
    std::lock_guard<std::mutex> guard(scheduleLock);
    entryCount = 0;
    storage_set_schedule(entries, 0);
}

size_t scheduler_get_entry_count(void) {
    std::lock_guard<std::mutex> guard(scheduleLock);
    return entryCount;
}

bool scheduler_get_entry(size_t index, ScheduleEntry* entry) {
    std::lock_guard<std::mutex> guard(scheduleLock);
    if (index >= entryCount) {
        return false;
    }
    *entry = entries[index];
    return true;
}

void scheduler_get_time(int* hour, int* minute, int* second) {
    std::lock_guard<std::mutex> guard(scheduleLock);
    time_t now = time(nullptr);
    struct tm timeInfo;
    if (now > 1700000000 && localtime_r(&now, &timeInfo)) {
        if (hour) *hour = timeInfo.tm_hour;
        if (minute) *minute = timeInfo.tm_min;
        if (second) *second = timeInfo.tm_sec;
    } else {
        if (hour) *hour = 0;
        if (minute) *minute = 0;
        if (second) *second = 0;
    }
}

bool scheduler_is_time_valid(void) {
    return time(nullptr) > 1700000000;
}

bool scheduler_set_timezone(const char* tz) {
    std::lock_guard<std::mutex> guard(scheduleLock);
    if (!tz || !*tz || strlen(tz) >= sizeof(currentTimezone) || !storage_set_timezone(tz)) return false;
    strncpy(currentTimezone, tz, sizeof(currentTimezone) - 1);
    currentTimezone[sizeof(currentTimezone) - 1] = '\0';

    // Apply timezone
    setenv("TZ", currentTimezone, 1);
    tzset();

    sys_log(LOG_INFO, "Timezone set: %s", currentTimezone);
    return true;
}

void scheduler_get_timezone(char* tz, size_t maxLen) {
    std::lock_guard<std::mutex> guard(scheduleLock);
    if (!tz || !maxLen) return;
    strncpy(tz, currentTimezone, maxLen - 1);
    tz[maxLen - 1] = '\0';
}
