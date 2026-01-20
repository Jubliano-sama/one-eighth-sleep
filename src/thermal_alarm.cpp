#include "thermal_alarm.h"
#include "scheduler.h"
#include "storage.h"
#include "config.h"

static ThermalAlarmConfig config = {
    .enabled = false,
    .hour = 7,
    .minute = 0,
    .targetTemp = 28.0f,
    .rampMinutes = THERMAL_ALARM_RAMP_MINUTES
};

static bool alarmActive = false;
static bool alarmSnoozed = false;
static bool shouldShutoff = false;
static float currentTarget = NAN;
static unsigned long lastLogTime = 0;

void thermal_alarm_init(void) {
    // Load from storage
    storage_get_thermal_alarm(&config.hour, &config.minute,
                              &config.targetTemp, &config.enabled);
    config.rampMinutes = THERMAL_ALARM_RAMP_MINUTES;

    Serial.printf("[ThermalAlarm] Initialized: %02d:%02d, %.1f°C, %s\n",
                  config.hour, config.minute, config.targetTemp,
                  config.enabled ? "enabled" : "disabled");
}

void thermal_alarm_loop(void) {
    if (!config.enabled || alarmSnoozed) {
        alarmActive = false;
        currentTarget = NAN;
        shouldShutoff = false;
        return;
    }

    int hour, minute, second;
    scheduler_get_time(&hour, &minute, &second);

    // Calculate time relative to alarm
    int currentMinutes = hour * 60 + minute;
    int alarmMinutes = config.hour * 60 + config.minute;

    // Calculate minutes since/until alarm (negative = after alarm)
    int minutesDiff = alarmMinutes - currentMinutes;

    // Handle day wrap - if diff is large, we're near midnight transition
    if (minutesDiff > 12 * 60) {
        minutesDiff -= 24 * 60;  // e.g., alarm at 1:00, current at 23:00 -> -2 hours until
    } else if (minutesDiff < -12 * 60) {
        minutesDiff += 24 * 60;  // e.g., alarm at 23:00, current at 1:00 -> 2 hours after
    }

    // Phase 1: Ramp period (20 min before alarm to alarm time)
    if (minutesDiff > 0 && minutesDiff <= config.rampMinutes) {
        alarmActive = true;
        shouldShutoff = false;

        // Calculate ramp progress (0.0 at start, 1.0 at alarm time)
        float progress = 1.0f - ((float)minutesDiff / config.rampMinutes);

        // Get current scheduled temperature (or use a default)
        float startTemp = scheduler_get_current_target();
        if (isnan(startTemp)) {
            startTemp = TEMP_DEFAULT_TARGET;
        }

        // Interpolate temperature
        currentTarget = startTemp + (config.targetTemp - startTemp) * progress;

        // Log every 5 minutes to avoid spam
        if (millis() - lastLogTime > 300000) {
            lastLogTime = millis();
            Serial.printf("[ThermalAlarm] Ramping: %.1f%% -> %.1f°C\n",
                          progress * 100, currentTarget);
        }
    }
    // Phase 2: Post-alarm active period (alarm time to 30 min after)
    else if (minutesDiff <= 0 && minutesDiff > -THERMAL_ALARM_SHUTOFF_MINUTES) {
        alarmActive = true;
        shouldShutoff = false;
        currentTarget = config.targetTemp;

        // Log every 5 minutes to avoid spam
        if (millis() - lastLogTime > 300000) {
            lastLogTime = millis();
            Serial.printf("[ThermalAlarm] Active: maintaining %.1f°C (%d min after alarm)\n",
                          currentTarget, -minutesDiff);
        }
    }
    // Phase 3: Auto-shutoff (30+ min after alarm)
    else if (minutesDiff <= -THERMAL_ALARM_SHUTOFF_MINUTES && minutesDiff > -60) {
        // Signal shutoff for 30 minutes after shutoff point
        if (!shouldShutoff) {
            Serial.println("[ThermalAlarm] Auto-shutoff triggered (30 min after alarm)");
        }
        alarmActive = false;
        shouldShutoff = true;
        currentTarget = NAN;
    }
    // Phase 4: Outside alarm window
    else {
        alarmActive = false;
        shouldShutoff = false;
        currentTarget = NAN;

        // Reset snooze at midnight (check range to handle 30s interval)
        if (hour == 0 && minute < 2) {
            alarmSnoozed = false;
        }
    }
}

void thermal_alarm_set(const ThermalAlarmConfig* cfg) {
    config = *cfg;
    alarmSnoozed = false;

    storage_set_thermal_alarm(config.hour, config.minute,
                              config.targetTemp, config.enabled);

    Serial.printf("[ThermalAlarm] Set: %02d:%02d, %.1f°C, ramp %d min\n",
                  config.hour, config.minute, config.targetTemp, config.rampMinutes);
}

void thermal_alarm_get(ThermalAlarmConfig* cfg) {
    *cfg = config;
}

void thermal_alarm_enable(bool enable) {
    config.enabled = enable;
    alarmSnoozed = false;

    storage_set_thermal_alarm(config.hour, config.minute,
                              config.targetTemp, config.enabled);

    Serial.printf("[ThermalAlarm] %s\n", enable ? "Enabled" : "Disabled");
}

bool thermal_alarm_is_enabled(void) {
    return config.enabled;
}

bool thermal_alarm_is_active(void) {
    return alarmActive;
}

float thermal_alarm_get_target(void) {
    return currentTarget;
}

bool thermal_alarm_should_shutoff(void) {
    return shouldShutoff;
}

void thermal_alarm_snooze(void) {
    alarmSnoozed = true;
    alarmActive = false;
    currentTarget = NAN;
    Serial.println("[ThermalAlarm] Snoozed");
}
