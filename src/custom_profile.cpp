#include "custom_profile.h"
#include "scheduler.h"
#include "config.h"
#include "sys_log.h"
#include "temperature.h"

// All profiles stored in memory
static CustomProfile profiles[MAX_PROFILES];
static uint8_t activeProfileIndex = 0;

// Pointer to currently active profile for convenience
static CustomProfile* profile = &profiles[0];

static float currentTarget = NAN;
static float currentProgress = -1.0f;
static unsigned long lastLogTime = 0;

// Session start time for elapsed-time profiles
static unsigned long sleepStartMillis = 0;

// Pre-warming state
static bool preWarmEnabled = false;
static bool preWarming = false;

// Helper: convert hour:minute to minutes since midnight
static int timeToMinutes(int hour, int minute) {
    return hour * 60 + minute;
}

// Helper: calculate sleep session duration in minutes
static int getSleepDurationMinutes(void) {
    int bedtimeMin = timeToMinutes(profile->bedtimeHour, profile->bedtimeMinute);
    int wakeMin = timeToMinutes(profile->wakeHour, profile->wakeMinute);

    // Handle overnight sleep (e.g., 22:00 to 07:00)
    if (wakeMin <= bedtimeMin) {
        wakeMin += 24 * 60;  // Add 24 hours
    }

    return wakeMin - bedtimeMin;
}

// Helper: check if current time is within sleep window
static bool isInSleepWindow(int currentMinutes, int* minutesIntoBed) {
    int bedtimeMin = timeToMinutes(profile->bedtimeHour, profile->bedtimeMinute);
    int wakeMin = timeToMinutes(profile->wakeHour, profile->wakeMinute);

    // Handle overnight sleep
    if (wakeMin <= bedtimeMin) {
        // Sleep crosses midnight
        if (currentMinutes >= bedtimeMin) {
            // After bedtime, before midnight
            *minutesIntoBed = currentMinutes - bedtimeMin;
            return true;
        } else if (currentMinutes < wakeMin) {
            // After midnight, before wake
            *minutesIntoBed = (24 * 60 - bedtimeMin) + currentMinutes;
            return true;
        }
    } else {
        // Same-day sleep (e.g., nap from 14:00 to 16:00)
        if (currentMinutes >= bedtimeMin && currentMinutes < wakeMin) {
            *minutesIntoBed = currentMinutes - bedtimeMin;
            return true;
        }
    }

    *minutesIntoBed = 0;
    return false;
}

// Calculate target for elapsed-time mode (timeValue = minutes since sleep start)
static float calculateElapsedTarget(int elapsedMinutes) {
    if (profile->pointCount == 0) return NAN;
    if (profile->pointCount == 1) return profile->points[0].targetTemp;

    if (elapsedMinutes < 0) elapsedMinutes = 0;

    int prevIdx = -1;
    int nextIdx = -1;

    for (uint8_t i = 0; i < profile->pointCount; i++) {
        if ((int)profile->points[i].timeValue <= elapsedMinutes) {
            prevIdx = i;
        }
    }

    for (uint8_t i = 0; i < profile->pointCount; i++) {
        if ((int)profile->points[i].timeValue > elapsedMinutes) {
            nextIdx = i;
            break;
        }
    }

    // Before first point - use first point's temp
    if (prevIdx == -1) {
        return profile->points[0].targetTemp;
    }
    // After last point - hold last point's temp
    if (nextIdx == -1) {
        return profile->points[profile->pointCount - 1].targetTemp;
    }

    int prevTime = profile->points[prevIdx].timeValue;
    float prevTemp = profile->points[prevIdx].targetTemp;
    int nextTime = profile->points[nextIdx].timeValue;
    float nextTemp = profile->points[nextIdx].targetTemp;

    if (nextTime == prevTime) {
        return prevTemp;
    }

    float t = (float)(elapsedMinutes - prevTime) / (nextTime - prevTime);
    return prevTemp + t * (nextTemp - prevTemp);
}

// Calculate target for percentage-based mode
// Handles edge cases: if progress exceeds 100%, continue with last temp
static float calculatePercentBasedTarget(float progressPercent) {
    if (profile->pointCount == 0) return NAN;
    if (profile->pointCount == 1) return profile->points[0].targetTemp;

    // Clamp progress to reasonable range, but allow going past 100%
    // (this handles wake time being after profile end - continue with last temp)
    if (progressPercent < 0) progressPercent = 0;

    // Progress is 0-100, points have timeValue as 0-100
    int prevIdx = -1;
    int nextIdx = -1;

    for (uint8_t i = 0; i < profile->pointCount; i++) {
        if (profile->points[i].timeValue <= progressPercent) {
            prevIdx = i;
        }
    }

    for (uint8_t i = 0; i < profile->pointCount; i++) {
        if (profile->points[i].timeValue > progressPercent) {
            nextIdx = i;
            break;
        }
    }

    // Handle edge cases
    if (prevIdx == -1) {
        // Before first point - use first point's temp
        return profile->points[0].targetTemp;
    }
    if (nextIdx == -1) {
        // After last point (or past 100%) - use last point's temp
        // This handles the case where wake time extends past the profile end
        return profile->points[profile->pointCount - 1].targetTemp;
    }

    // Interpolate between points
    uint8_t prevPercent = profile->points[prevIdx].timeValue;
    float prevTemp = profile->points[prevIdx].targetTemp;
    uint8_t nextPercent = profile->points[nextIdx].timeValue;
    float nextTemp = profile->points[nextIdx].targetTemp;

    if (nextPercent == prevPercent) {
        return prevTemp;
    }

    float t = (progressPercent - prevPercent) / (float)(nextPercent - prevPercent);
    return prevTemp + t * (nextTemp - prevTemp);
}

void custom_profile_init(void) {
    // Load all profiles from storage
    for (uint8_t i = 0; i < MAX_PROFILES; i++) {
        storage_get_custom_profile(&profiles[i], i);
    }

    // Load active profile index
    activeProfileIndex = storage_get_active_profile_index();
    if (activeProfileIndex >= MAX_PROFILES) activeProfileIndex = 0;
    profile = &profiles[activeProfileIndex];

    sys_log(LOG_INFO, "Custom profiles: %d loaded, active=%d '%s'", MAX_PROFILES, activeProfileIndex, profile->name);
    sys_log(LOG_INFO, "Active profile: %s, mode=%s, %d pts", profile->enabled ? "on" : "off", profile->mode == PROFILE_MODE_ELAPSED ? "elapsed" : "pct", profile->pointCount);

    if (profile->mode == PROFILE_MODE_PERCENT) {
        sys_log(LOG_INFO, "Sleep window: %02d:%02d - %02d:%02d", profile->bedtimeHour, profile->bedtimeMinute, profile->wakeHour, profile->wakeMinute);
    }
}

void custom_profile_loop(void) {
    if (!profile->enabled || profile->pointCount == 0) {
        currentTarget = NAN;
        currentProgress = -1.0f;
        preWarming = false;
        return;
    }

    // Pre-warming phase: target first point's temp, wait for user to start profile
    if (preWarming) {
        float firstTemp = profile->points[0].targetTemp;
        currentTarget = firstTemp;
        currentProgress = -1.0f;  // Not in profile yet

        // Log periodically during pre-warm
        if (millis() - lastLogTime > 300000) {
            lastLogTime = millis();
            float currentTemp = temperature_get_cached();
            sys_log(LOG_INFO, "Pre-warming: current=%.1f°C, target=%.1f°C", currentTemp, firstTemp);
        }
        return;
    }

    if (profile->mode == PROFILE_MODE_ELAPSED) {
        // Elapsed-time: active only after session started
        if (sleepStartMillis == 0) {
            currentTarget = NAN;
            currentProgress = -1.0f;
            return;
        }

        int elapsedMinutes = (millis() - sleepStartMillis) / 60000;
        currentTarget = calculateElapsedTarget(elapsedMinutes);

        // Progress based on last point's time value
        uint16_t lastTime = profile->points[profile->pointCount - 1].timeValue;
        currentProgress = lastTime > 0 ? (float)elapsedMinutes / lastTime : 1.0f;
    } else {
        // Percentage-based: uses session start time like elapsed mode
        if (sleepStartMillis == 0) {
            currentTarget = NAN;
            currentProgress = -1.0f;
            return;
        }

        int sleepDuration = getSleepDurationMinutes();
        int minutesIntoBed = (millis() - sleepStartMillis) / 60000;
        currentProgress = (float)minutesIntoBed / sleepDuration;
        // Progress can exceed 1.0 past the sleep window
        // calculatePercentBasedTarget holds last point's temp indefinitely
        float progressPercent = currentProgress * 100.0f;
        currentTarget = calculatePercentBasedTarget(progressPercent);
    }

    // Log periodically (every 5 minutes) when active
    if (!isnan(currentTarget) && millis() - lastLogTime > 300000) {
        lastLogTime = millis();
        if (profile->mode == PROFILE_MODE_PERCENT) {
            sys_log(LOG_INFO, "Profile progress: %.1f%%, target: %.1f°C", currentProgress * 100, currentTarget);
        } else {
            int elapsedMin = (millis() - sleepStartMillis) / 60000;
            sys_log(LOG_INFO, "Profile elapsed %dh%02dm, target: %.1f°C", elapsedMin / 60, elapsedMin % 60, currentTarget);
        }
    }
}

void custom_profile_start_session(bool preWarm) {
    preWarmEnabled = preWarm;
    if (preWarm && profile->enabled && profile->pointCount > 0) {
        // Start in pre-warm phase: target first point, don't start elapsed timer yet
        preWarming = true;
        sleepStartMillis = 0;
        sys_log(LOG_INFO, "Pre-warming to %.1f°C for profile '%s'", profile->points[0].targetTemp, profile->name);
    } else {
        // No pre-warm: start profile immediately
        preWarming = false;
        sleepStartMillis = millis();
        sys_log(LOG_INFO, "Sleep session started for profile '%s'", profile->name);
    }
}

void custom_profile_end_prewarm(void) {
    if (!preWarming) return;
    // Set start time BEFORE clearing preWarming flag to avoid race with
    // custom_profile_loop() which checks sleepStartMillis == 0 when !preWarming
    sleepStartMillis = millis();
    preWarming = false;
    sys_log(LOG_INFO, "Pre-warm ended by user, profile started for '%s'", profile->name);
}

bool custom_profile_is_prewarming(void) {
    return preWarming;
}

void custom_profile_set(const CustomProfile* cfg, uint8_t index) {
    if (index >= MAX_PROFILES) index = 0;

    profiles[index] = *cfg;
    storage_set_custom_profile(cfg, index);

    sys_log(LOG_INFO, "Profile %d '%s' set: %s, mode=%s, %d pts", index, cfg->name, cfg->enabled ? "on" : "off", cfg->mode == PROFILE_MODE_ELAPSED ? "elapsed" : "pct", cfg->pointCount);

    // Update active profile pointer if this is the active one
    if (index == activeProfileIndex) {
        profile = &profiles[index];
    }
}

void custom_profile_get(CustomProfile* cfg, uint8_t index) {
    if (index >= MAX_PROFILES) index = 0;
    *cfg = profiles[index];
}

void custom_profile_set_active(uint8_t index) {
    if (index >= MAX_PROFILES) index = 0;
    activeProfileIndex = index;
    profile = &profiles[index];
    storage_set_active_profile_index(index);

    sys_log(LOG_INFO, "Switched to profile %d '%s'", index, profile->name);
}

uint8_t custom_profile_get_active(void) {
    return activeProfileIndex;
}

bool custom_profile_is_active(void) {
    return profile->enabled && (preWarming || !isnan(currentTarget));
}

float custom_profile_get_target(void) {
    return currentTarget;
}

float custom_profile_get_progress(void) {
    return currentProgress;
}
