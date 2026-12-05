#include "thermal_alarm.h"
#include "scheduler.h"
#include "storage.h"
#include "config.h"
#include "sys_log.h"

#include <mutex>

static std::mutex alarmLock;
static ThermalAlarmConfig config = {
    .enabled = false,
    .hour = 7,
    .minute = 0,
    .targetTemp = 28.0f,
    .rampMinutes = THERMAL_ALARM_RAMP_MINUTES,
    .shutoffMinutes = THERMAL_ALARM_SHUTOFF_MINUTES
};

static bool alarmActive, shouldShutoff;
static float currentTarget = NAN;
static bool alarmPinEnabled, alarmPinActive;
static uint16_t alarmPinDuration = 60;
static uint32_t alarmPinStartTime, wakeEpoch, snoozedEpoch, lastPinEpoch;

static void lower_pin() {
    digitalWrite(PIN_ALARM_OUT, LOW);
    alarmPinActive = false;
}

void thermal_alarm_init(void) {
    std::lock_guard<std::mutex> guard(alarmLock);
    // Load from storage
    storage_get_thermal_alarm(&config.hour, &config.minute,
                              &config.targetTemp, &config.enabled);
    storage_get_alarm_timings(&config.rampMinutes, &config.shutoffMinutes);
    storage_get_alarm_pin(&alarmPinEnabled, &alarmPinDuration);

    // Initialize alarm pin GPIO
    pinMode(PIN_ALARM_OUT, OUTPUT);
    digitalWrite(PIN_ALARM_OUT, LOW);
    wakeEpoch = snoozedEpoch = lastPinEpoch = 0;

    sys_log(LOG_INFO, "Thermal alarm init: %02d:%02d, %.1f°C, %s", config.hour, config.minute, config.targetTemp, config.enabled ? "enabled" : "disabled");
}

static void evaluate_locked() {
    time_t now = time(nullptr);
    bool armed = wakeEpoch && config.enabled && now > 1700000000;
    int64_t since = int64_t(now) - wakeEpoch;
    bool elapsed = since >= int64_t(config.shutoffMinutes) * 60;
    shouldShutoff = armed && elapsed;
    bool audible = armed && snoozedEpoch != wakeEpoch && alarmPinEnabled && since >= 0 &&
                   (!elapsed || (config.shutoffMinutes == 0 && since == 0));
    if (alarmPinActive && (!audible || uint32_t(millis() - alarmPinStartTime) >= alarmPinDuration * 1000UL))
        lower_pin();
    if (audible && wakeEpoch > lastPinEpoch && alarmPinDuration) {
        lastPinEpoch = wakeEpoch;
        alarmPinStartTime = millis();
        alarmPinActive = true;
        digitalWrite(PIN_ALARM_OUT, HIGH);
    }
    alarmActive = armed && !elapsed && snoozedEpoch != wakeEpoch && since >= -int64_t(config.rampMinutes) * 60;
    currentTarget = alarmActive ? config.targetTemp : NAN;
}

void thermal_alarm_arm(uint32_t occurrence) {
    std::lock_guard<std::mutex> guard(alarmLock);
    if (wakeEpoch != occurrence) lower_pin();
    wakeEpoch = occurrence;
    evaluate_locked();
}

void thermal_alarm_tick_pin() {
    std::lock_guard<std::mutex> guard(alarmLock);
    if (alarmPinActive && uint32_t(millis() - alarmPinStartTime) >= alarmPinDuration * 1000UL) lower_pin();
}

void thermal_alarm_loop(void) {
    std::lock_guard<std::mutex> guard(alarmLock);
    evaluate_locked();
}

bool thermal_alarm_valid(const ThermalAlarmConfig& cfg) {
    return cfg.rampMinutes <= ALARM_MAX_MINUTES && cfg.shutoffMinutes <= ALARM_MAX_MINUTES &&
           cfg.hour <= 23 && cfg.minute <= 59 && isfinite(cfg.targetTemp);
}

bool thermal_alarm_set(const ThermalAlarmConfig* cfg, bool persist, uint32_t occurrence) {
    if (!thermal_alarm_valid(*cfg)) return false;
    if (persist && (!storage_set_thermal_alarm(cfg->hour, cfg->minute, cfg->targetTemp, cfg->enabled) ||
                    !storage_set_alarm_timings(cfg->rampMinutes, cfg->shutoffMinutes))) return false;
    std::lock_guard<std::mutex> guard(alarmLock);
    if (occurrence != UINT32_MAX) wakeEpoch = occurrence;
    config = *cfg;
    lower_pin();
    evaluate_locked();
    return true;
}

void thermal_alarm_get(ThermalAlarmConfig* cfg) {
    std::lock_guard<std::mutex> guard(alarmLock);
    *cfg = config;
}

void thermal_alarm_enable(bool enable) {
    std::lock_guard<std::mutex> guard(alarmLock);
    config.enabled = enable;
    evaluate_locked();

    storage_set_thermal_alarm(config.hour, config.minute,
                              config.targetTemp, config.enabled);

    sys_log(LOG_INFO, "Thermal alarm %s", enable ? "enabled" : "disabled");
}

bool thermal_alarm_is_enabled(void) {
    std::lock_guard<std::mutex> guard(alarmLock);
    return config.enabled;
}

bool thermal_alarm_is_active(void) {
    std::lock_guard<std::mutex> guard(alarmLock);
    return alarmActive;
}

float thermal_alarm_get_target(void) {
    std::lock_guard<std::mutex> guard(alarmLock);
    return currentTarget;
}

bool thermal_alarm_should_shutoff(void) {
    std::lock_guard<std::mutex> guard(alarmLock);
    return shouldShutoff;
}

void thermal_alarm_snooze(void) {
    std::lock_guard<std::mutex> guard(alarmLock);
    snoozedEpoch = wakeEpoch;
    evaluate_locked();
    sys_log(LOG_INFO, "Thermal alarm snoozed");
}

bool thermal_alarm_set_timings(uint32_t rampMinutes, uint32_t shutoffMinutes) {
    if (rampMinutes > ALARM_MAX_MINUTES || shutoffMinutes > ALARM_MAX_MINUTES ||
        !storage_set_alarm_timings(rampMinutes, shutoffMinutes)) return false;
    std::lock_guard<std::mutex> guard(alarmLock);
    config.rampMinutes = rampMinutes;
    config.shutoffMinutes = shutoffMinutes;
    lower_pin();
    evaluate_locked();
    sys_log(LOG_INFO, "Alarm timings: ramp %lu min, shutoff %lu min",
            (unsigned long)rampMinutes, (unsigned long)shutoffMinutes);
    return true;
}

// Alarm pin configuration functions
bool thermal_alarm_set_pin_config(bool enabled, uint16_t duration, uint8_t snooze) {
    if (!storage_set_alarm_pin(enabled, duration)) return false;
    std::lock_guard<std::mutex> guard(alarmLock);
    alarmPinEnabled = enabled;
    alarmPinDuration = duration;
    (void)snooze;  // Snooze dismisses alarm entirely via thermal_alarm_snooze()
    evaluate_locked();
    sys_log(LOG_INFO, "Alarm pin config: %s, %d sec", enabled ? "enabled" : "disabled", duration);
    return true;
}

bool thermal_alarm_is_pin_active(void) {
    std::lock_guard<std::mutex> guard(alarmLock);
    return alarmPinActive;
}
