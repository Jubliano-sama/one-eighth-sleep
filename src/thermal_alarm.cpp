#include "thermal_alarm.h"
#include "scheduler.h"
#include "storage.h"
#include "config.h"
#include "sys_log.h"

static ThermalAlarmConfig config = {
    .enabled = false,
    .hour = 7,
    .minute = 0,
    .targetTemp = 28.0f,
    .rampMinutes = THERMAL_ALARM_RAMP_MINUTES,
    .shutoffMinutes = config.shutoffMinutes
};

static bool alarmActive = false;
static bool alarmSnoozed = false;
static bool shouldShutoff = false;
static float currentTarget = NAN;
static unsigned long lastLogTime = 0;

// Alarm pin (buzzer/vibration) state
static bool alarmPinEnabled = false;
static uint16_t alarmPinDuration = 60;   // seconds
static bool alarmPinActive = false;
static unsigned long alarmPinStartTime = 0;
static bool alarmPinTriggeredToday = false;
static bool loggedActivation = false;

void thermal_alarm_init(void) {
    // Load from storage
    storage_get_thermal_alarm(&config.hour, &config.minute,
                              &config.targetTemp, &config.enabled);
    storage_get_alarm_timings(&config.rampMinutes, &config.shutoffMinutes);
    storage_get_alarm_pin(&alarmPinEnabled, &alarmPinDuration);

    // Initialize alarm pin GPIO
    pinMode(PIN_ALARM_OUT, OUTPUT);
    digitalWrite(PIN_ALARM_OUT, LOW);

    sys_log(LOG_INFO, "Thermal alarm init: %02d:%02d, %.1f°C, %s", config.hour, config.minute, config.targetTemp, config.enabled ? "enabled" : "disabled");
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

    // Phase 1: Step change period (20 min before alarm to alarm time)
    // Immediately jump to alarm target temperature (no gradual ramp)
    if (minutesDiff > 0 && minutesDiff <= config.rampMinutes) {
        alarmActive = true;
        shouldShutoff = false;

        // Immediate step change to alarm target
        currentTarget = config.targetTemp;

        // Log once when alarm activates
        if (!loggedActivation) {
            loggedActivation = true;
            sys_log(LOG_INFO, "Thermal alarm active: step to %.1f°C", currentTarget);
        }
    }
    // Phase 2: Post-alarm active period (alarm time to 30 min after)
    else if (minutesDiff <= 0 && minutesDiff > -config.shutoffMinutes) {
        alarmActive = true;
        shouldShutoff = false;
        currentTarget = config.targetTemp;

        // Trigger alarm pin at exact wake time (if enabled and not already triggered today)
        if (alarmPinEnabled && !alarmPinTriggeredToday && !alarmSnoozed) {
            if (!alarmPinActive) {
                alarmPinActive = true;
                alarmPinStartTime = millis();
                alarmPinTriggeredToday = true;
                digitalWrite(PIN_ALARM_OUT, HIGH);
                sys_log(LOG_INFO, "Alarm pin activated (wake time)");
            }
        }

        // Turn off alarm pin after duration
        if (alarmPinActive && (millis() - alarmPinStartTime >= alarmPinDuration * 1000UL)) {
            alarmPinActive = false;
            digitalWrite(PIN_ALARM_OUT, LOW);
            sys_log(LOG_INFO, "Alarm pin deactivated");
        }

        // Log every 5 minutes to avoid spam
        if (millis() - lastLogTime > 300000) {
            lastLogTime = millis();
            sys_log(LOG_INFO, "Thermal alarm: %.1f°C (%d min post-alarm)", currentTarget, -minutesDiff);
        }
    }
    // Phase 3: Auto-shutoff (30+ min after alarm)
    else if (minutesDiff <= -config.shutoffMinutes && minutesDiff > -60) {
        // Signal shutoff for 30 minutes after shutoff point
        if (!shouldShutoff) {
            sys_log(LOG_INFO, "Thermal alarm auto-shutoff");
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
        loggedActivation = false;

        // Turn off alarm pin if outside window
        if (alarmPinActive) {
            alarmPinActive = false;
            digitalWrite(PIN_ALARM_OUT, LOW);
        }

        // Reset snooze and alarm pin trigger at midnight
        if (hour == 0 && minute < 2) {
            alarmSnoozed = false;
            alarmPinTriggeredToday = false;
        }
    }
}

void thermal_alarm_set(const ThermalAlarmConfig* cfg) {
    config = *cfg;
    alarmSnoozed = false;

    storage_set_thermal_alarm(config.hour, config.minute,
                              config.targetTemp, config.enabled);
    storage_set_alarm_timings(config.rampMinutes, config.shutoffMinutes);

    sys_log(LOG_INFO, "Thermal alarm set: %02d:%02d, %.1f°C, ramp %d min, shutoff %d min",
            config.hour, config.minute, config.targetTemp, config.rampMinutes, config.shutoffMinutes);
}

void thermal_alarm_get(ThermalAlarmConfig* cfg) {
    *cfg = config;
}

void thermal_alarm_enable(bool enable) {
    config.enabled = enable;
    alarmSnoozed = false;

    storage_set_thermal_alarm(config.hour, config.minute,
                              config.targetTemp, config.enabled);

    sys_log(LOG_INFO, "Thermal alarm %s", enable ? "enabled" : "disabled");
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

    // Turn off alarm pin immediately
    if (alarmPinActive) {
        alarmPinActive = false;
        digitalWrite(PIN_ALARM_OUT, LOW);
    }

    sys_log(LOG_INFO, "Thermal alarm snoozed");
}

void thermal_alarm_set_timings(uint8_t rampMinutes, uint8_t shutoffMinutes) {
    config.rampMinutes = rampMinutes;
    config.shutoffMinutes = shutoffMinutes;
    storage_set_alarm_timings(rampMinutes, shutoffMinutes);
    sys_log(LOG_INFO, "Alarm timings: ramp %d min, shutoff %d min", rampMinutes, shutoffMinutes);
}

// Alarm pin configuration functions
void thermal_alarm_set_pin_config(bool enabled, uint16_t duration, uint8_t snooze) {
    alarmPinEnabled = enabled;
    alarmPinDuration = duration;
    (void)snooze;  // Snooze dismisses alarm entirely via thermal_alarm_snooze()
    storage_set_alarm_pin(enabled, duration);
    sys_log(LOG_INFO, "Alarm pin config: %s, %d sec", enabled ? "enabled" : "disabled", duration);
}

bool thermal_alarm_is_pin_active(void) {
    return alarmPinActive;
}
