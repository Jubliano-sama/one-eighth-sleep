#include "custom_profile.h"
#include "scheduler.h"
#include "config.h"

static CustomProfile profile = {
    .enabled = false,
    .mode = PROFILE_MODE_HOUR,
    .pointCount = 0,
    .points = {},
    .bedtimeHour = 22,
    .bedtimeMinute = 0,
    .wakeHour = 7,
    .wakeMinute = 0
};

static float currentTarget = NAN;
static float currentProgress = -1.0f;
static unsigned long lastLogTime = 0;

// Helper: convert hour:minute to minutes since midnight
static int timeToMinutes(int hour, int minute) {
    return hour * 60 + minute;
}

// Helper: calculate sleep session duration in minutes
static int getSleepDurationMinutes(void) {
    int bedtimeMin = timeToMinutes(profile.bedtimeHour, profile.bedtimeMinute);
    int wakeMin = timeToMinutes(profile.wakeHour, profile.wakeMinute);

    // Handle overnight sleep (e.g., 22:00 to 07:00)
    if (wakeMin <= bedtimeMin) {
        wakeMin += 24 * 60;  // Add 24 hours
    }

    return wakeMin - bedtimeMin;
}

// Helper: check if current time is within sleep window
static bool isInSleepWindow(int currentMinutes, int* minutesIntoBed) {
    int bedtimeMin = timeToMinutes(profile.bedtimeHour, profile.bedtimeMinute);
    int wakeMin = timeToMinutes(profile.wakeHour, profile.wakeMinute);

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

// Helper: interpolate temperature between two points
static float interpolateTemp(float progress, uint8_t time1, float temp1, uint8_t time2, float temp2) {
    if (time2 == time1) return temp1;  // Avoid division by zero

    float t = (progress - time1) / (float)(time2 - time1);
    return temp1 + t * (temp2 - temp1);
}

// Calculate target for hour-based mode
static float calculateHourBasedTarget(int hour) {
    if (profile.pointCount == 0) return NAN;
    if (profile.pointCount == 1) return profile.points[0].targetTemp;

    // Sort points by time (they should already be sorted, but be safe)
    // Find surrounding points for current hour
    int prevIdx = -1;
    int nextIdx = -1;

    for (uint8_t i = 0; i < profile.pointCount; i++) {
        if (profile.points[i].timeValue <= hour) {
            prevIdx = i;
        }
    }

    for (uint8_t i = 0; i < profile.pointCount; i++) {
        if (profile.points[i].timeValue > hour) {
            nextIdx = i;
            break;
        }
    }

    // Handle wrap-around (e.g., between 23:00 and 02:00)
    if (prevIdx == -1) {
        // Current hour is before first point, wrap to last point
        prevIdx = profile.pointCount - 1;
    }
    if (nextIdx == -1) {
        // Current hour is after last point, wrap to first point
        nextIdx = 0;
    }

    uint8_t prevTime = profile.points[prevIdx].timeValue;
    float prevTemp = profile.points[prevIdx].targetTemp;
    uint8_t nextTime = profile.points[nextIdx].timeValue;
    float nextTemp = profile.points[nextIdx].targetTemp;

    // Handle wrap-around interpolation
    int adjustedHour = hour;
    int adjustedNextTime = nextTime;

    if (nextTime < prevTime) {
        // Next point wraps to next day
        adjustedNextTime += 24;
        if (hour < prevTime) {
            adjustedHour += 24;
        }
    }

    // Linear interpolation
    if (adjustedNextTime == prevTime) {
        return prevTemp;
    }

    float t = (float)(adjustedHour - prevTime) / (adjustedNextTime - prevTime);
    return prevTemp + t * (nextTemp - prevTemp);
}

// Calculate target for percentage-based mode
static float calculatePercentBasedTarget(float progressPercent) {
    if (profile.pointCount == 0) return NAN;
    if (profile.pointCount == 1) return profile.points[0].targetTemp;

    // Progress is 0-100, points have timeValue as 0-100
    int prevIdx = -1;
    int nextIdx = -1;

    for (uint8_t i = 0; i < profile.pointCount; i++) {
        if (profile.points[i].timeValue <= progressPercent) {
            prevIdx = i;
        }
    }

    for (uint8_t i = 0; i < profile.pointCount; i++) {
        if (profile.points[i].timeValue > progressPercent) {
            nextIdx = i;
            break;
        }
    }

    // Handle edge cases
    if (prevIdx == -1) {
        // Before first point - use first point's temp
        return profile.points[0].targetTemp;
    }
    if (nextIdx == -1) {
        // After last point - use last point's temp
        return profile.points[profile.pointCount - 1].targetTemp;
    }

    // Interpolate between points
    uint8_t prevPercent = profile.points[prevIdx].timeValue;
    float prevTemp = profile.points[prevIdx].targetTemp;
    uint8_t nextPercent = profile.points[nextIdx].timeValue;
    float nextTemp = profile.points[nextIdx].targetTemp;

    if (nextPercent == prevPercent) {
        return prevTemp;
    }

    float t = (progressPercent - prevPercent) / (float)(nextPercent - prevPercent);
    return prevTemp + t * (nextTemp - prevTemp);
}

void custom_profile_init(void) {
    storage_get_custom_profile(&profile);

    Serial.printf("[CustomProfile] Initialized: %s, mode=%s, %d points\n",
                  profile.enabled ? "enabled" : "disabled",
                  profile.mode == PROFILE_MODE_HOUR ? "hour" : "percent",
                  profile.pointCount);

    if (profile.mode == PROFILE_MODE_PERCENT) {
        Serial.printf("[CustomProfile] Sleep window: %02d:%02d - %02d:%02d\n",
                      profile.bedtimeHour, profile.bedtimeMinute,
                      profile.wakeHour, profile.wakeMinute);
    }
}

void custom_profile_loop(void) {
    if (!profile.enabled || profile.pointCount == 0) {
        currentTarget = NAN;
        currentProgress = -1.0f;
        return;
    }

    int hour, minute, second;
    scheduler_get_time(&hour, &minute, &second);
    int currentMinutes = timeToMinutes(hour, minute);

    if (profile.mode == PROFILE_MODE_HOUR) {
        // Hour-based: always active, use current hour
        currentTarget = calculateHourBasedTarget(hour);
        currentProgress = hour / 24.0f;  // Just for display
    } else {
        // Percentage-based: only active during sleep window
        int minutesIntoBed;
        if (isInSleepWindow(currentMinutes, &minutesIntoBed)) {
            int sleepDuration = getSleepDurationMinutes();
            currentProgress = (float)minutesIntoBed / sleepDuration;
            float progressPercent = currentProgress * 100.0f;
            currentTarget = calculatePercentBasedTarget(progressPercent);
        } else {
            // Outside sleep window
            currentTarget = NAN;
            currentProgress = -1.0f;
        }
    }

    // Log periodically (every 5 minutes) when active
    if (!isnan(currentTarget) && millis() - lastLogTime > 300000) {
        lastLogTime = millis();
        if (profile.mode == PROFILE_MODE_PERCENT) {
            Serial.printf("[CustomProfile] Progress: %.1f%%, target: %.1f°C\n",
                          currentProgress * 100, currentTarget);
        } else {
            Serial.printf("[CustomProfile] Hour %d, target: %.1f°C\n",
                          hour, currentTarget);
        }
    }
}

void custom_profile_set(const CustomProfile* cfg) {
    profile = *cfg;
    storage_set_custom_profile(cfg);

    Serial.printf("[CustomProfile] Set: %s, mode=%s, %d points\n",
                  profile.enabled ? "enabled" : "disabled",
                  profile.mode == PROFILE_MODE_HOUR ? "hour" : "percent",
                  profile.pointCount);
}

void custom_profile_get(CustomProfile* cfg) {
    *cfg = profile;
}

bool custom_profile_is_active(void) {
    return profile.enabled && !isnan(currentTarget);
}

float custom_profile_get_target(void) {
    return currentTarget;
}

float custom_profile_get_progress(void) {
    return currentProgress;
}
