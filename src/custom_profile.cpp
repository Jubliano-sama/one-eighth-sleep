#include "custom_profile.h"
#include "scheduler.h"
#include "config.h"
#include "pid.h"
#include "sys_log.h"
#include "temperature.h"

#include <mutex>

static std::recursive_mutex profileLock;

// All profiles stored in memory
static CustomProfile profiles[MAX_PROFILES];
static uint8_t activeProfileIndex = 0;

// Pointer to currently active profile for convenience
static CustomProfile* profile = &profiles[0];

static float currentTarget = NAN;
static float currentProgress = -1.0f;
static unsigned long lastLogTime = 0;

// Session start time for elapsed-time profiles
static uint32_t sleepStartMillis = 0;
static int32_t elapsedOffsetSec = 0;

// Pre-warming state
static bool sessionUsesProfile = false;
static uint16_t sessionWakeMinutes;
static bool preWarming = false;

// Helper: convert hour:minute to minutes since midnight
static int timeToMinutes(int hour, int minute) {
    return hour * 60 + minute;
}

// Helper: calculate sleep session duration in minutes
static int getSleepDurationMinutes(void) {
    int bedtimeMin = timeToMinutes(profile->bedtimeHour, profile->bedtimeMinute);
    int wakeMin = sessionWakeMinutes;

    // Handle overnight sleep (e.g., 22:00 to 07:00)
    if (wakeMin <= bedtimeMin) {
        wakeMin += 24 * 60;  // Add 24 hours
    }

    return wakeMin - bedtimeMin;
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
    uint16_t prevPercent = profile->points[prevIdx].timeValue;
    float prevTemp = profile->points[prevIdx].targetTemp;
    uint16_t nextPercent = profile->points[nextIdx].timeValue;
    float nextTemp = profile->points[nextIdx].targetTemp;

    if (nextPercent == prevPercent) {
        return prevTemp;
    }

    float t = (progressPercent - prevPercent) / (float)(nextPercent - prevPercent);
    return prevTemp + t * (nextTemp - prevTemp);
}

void custom_profile_init(void) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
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

int32_t custom_profile_get_elapsed_minutes() {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    if (!sessionUsesProfile || preWarming || !profile->pointCount) return -1;
    int32_t elapsed = int32_t(uint32_t(millis() - sleepStartMillis) / 1000) + elapsedOffsetSec;
    return elapsed > 0 ? elapsed / 60 : 0;
}

void custom_profile_loop(void) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    if (!sessionUsesProfile || profile->pointCount == 0) {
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
        int elapsedMinutes = custom_profile_get_elapsed_minutes();
        currentTarget = calculateElapsedTarget(elapsedMinutes);

        // Progress based on last point's time value
        uint16_t lastTime = profile->points[profile->pointCount - 1].timeValue;
        currentProgress = lastTime > 0 ? (float)elapsedMinutes / lastTime : 1.0f;
    } else {
        // Percentage-based: uses session start time like elapsed mode
        int sleepDuration = getSleepDurationMinutes();
        int minutesIntoBed = custom_profile_get_elapsed_minutes();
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
            int elapsedMin = custom_profile_get_elapsed_minutes();
            sys_log(LOG_INFO, "Profile elapsed %dh%02dm, target: %.1f°C", elapsedMin / 60, elapsedMin % 60, currentTarget);
        }
    }
}

void custom_profile_start_session(bool useProfile, bool preWarm, uint16_t wakeMinutes, uint32_t elapsedMs, int32_t offsetSec) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    sessionWakeMinutes = wakeMinutes;
    elapsedOffsetSec = offsetSec;
    sleepStartMillis = millis() - elapsedMs;
    preWarming = useProfile && preWarm;
    sessionUsesProfile = useProfile;
    custom_profile_loop();
}

void custom_profile_stop_session() {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    sessionUsesProfile = false;
    preWarming = false;
    elapsedOffsetSec = 0;
    currentTarget = NAN;
    currentProgress = -1.0f;
}

void custom_profile_end_prewarm(void) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    if (!preWarming) return;
    sleepStartMillis = millis();
    elapsedOffsetSec = 0;
    preWarming = false;
    custom_profile_loop();
    sys_log(LOG_INFO, "Pre-warm ended by user, profile started for '%s'", profile->name);
}

bool custom_profile_is_prewarming(void) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    return preWarming;
}

bool custom_profile_points_valid(const CustomProfile& cfg) {
    float lo, hi;
    pid_get_temp_limits(&lo, &hi);
    if (cfg.pointCount > MAX_PROFILE_POINTS) return false;
    for (size_t i = 0; i < cfg.pointCount; ++i) {
        const auto& pt = cfg.points[i];
        if (!isfinite(pt.targetTemp) || pt.targetTemp < lo || pt.targetTemp > hi ||
            (cfg.mode == PROFILE_MODE_PERCENT && pt.timeValue > 100)) return false;
    }
    return true;
}

bool custom_profile_set(const CustomProfile* cfg, uint8_t index) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    if ((sessionUsesProfile && index == activeProfileIndex && !cfg->pointCount) ||
        index >= MAX_PROFILES || !custom_profile_points_valid(*cfg) || !storage_set_custom_profile(cfg, index)) return false;
    profiles[index] = *cfg;

    sys_log(LOG_INFO, "Profile %d '%s' set: %s, mode=%s, %d pts", index, cfg->name, cfg->enabled ? "on" : "off", cfg->mode == PROFILE_MODE_ELAPSED ? "elapsed" : "pct", cfg->pointCount);

    // Update active profile pointer if this is the active one
    if (index == activeProfileIndex) {
        profile = &profiles[index];
        custom_profile_loop();
    }
    return true;
}

void custom_profile_get(CustomProfile* cfg, uint8_t index) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    if (index >= MAX_PROFILES) index = 0;
    *cfg = profiles[index];
}

void custom_profile_set_active(uint8_t index) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    if (index >= MAX_PROFILES) index = 0;
    activeProfileIndex = index;
    profile = &profiles[index];
    storage_set_active_profile_index(index);

    sys_log(LOG_INFO, "Switched to profile %d '%s'", index, profile->name);
}

uint8_t custom_profile_get_active(void) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    return activeProfileIndex;
}

bool custom_profile_is_active(void) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    return sessionUsesProfile && (preWarming || !isnan(currentTarget));
}

float custom_profile_get_target(void) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    return currentTarget;
}

float custom_profile_get_progress(void) {
    std::lock_guard<std::recursive_mutex> guard(profileLock);
    return currentProgress;
}
