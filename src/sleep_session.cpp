#include "sleep_session.h"
#include "actuators.h"
#include "custom_profile.h"
#include "pid.h"
#include "recording.h"
#include "thermal_alarm.h"
#include "temperature.h"
#include "temp_safety.h"
#include "ff_scan.h"
#include "sys_log.h"
#include <atomic>
#include <chrono>
#include <mutex>

static std::timed_mutex nightLock;
static SleepCheckpoint night;
static constexpr uint32_t warmthDurationMs = 30 * 60000;
static bool hasNight, pending, warming, scanOwned;
static float scanTarget;
static uint32_t startedMs, profileMs, warmMs;
static std::atomic<unsigned long> activityMs{0}, timeoutMs{AUTO_SHUTOFF_MS};
static std::atomic<bool> on{false};

static uint32_t epochNow() {
    time_t now = time(nullptr);
    return now > 1700000000 ? uint32_t(now) : 0;
}

SleepSettings sleep_legacy_settings() {
    ThermalAlarmConfig alarm;
    thermal_alarm_get(&alarm);
    uint8_t index = custom_profile_get_active();
    CustomProfile profile;
    custom_profile_get(&profile, index);
    return {storage_get_target_temp(),
            alarm.targetTemp,
            alarm.rampMinutes,
            index,
            alarm.hour,
            alarm.minute,
            profile.enabled && profile.pointCount > 0,
            true,
            alarm.enabled};
}

SleepSettings sleep_defaults() {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    return hasNight ? night.settings : sleep_legacy_settings();
}

static void apply_night(uint32_t elapsedProfileMs) {
    const auto& s = night.settings;
    if (s.custom && custom_profile_get_active() != s.profileIndex)
        custom_profile_set_active(s.profileIndex);
    ThermalAlarmConfig alarm;
    thermal_alarm_get(&alarm);
    alarm.enabled = s.alarmEnabled;
    alarm.hour = s.wakeHour;
    alarm.minute = s.wakeMinute;
    alarm.targetTemp = s.alarmTarget;
    alarm.rampMinutes = s.preMinutes;
    alarm.shutoffMinutes = night.shutoffMinutes;
    thermal_alarm_set(&alarm, false, night.wakeEpoch);
    pid_set_setpoint(s.target);
    custom_profile_start_session(s.custom, night.preWarming, s.wakeHour * 60 + s.wakeMinute,
                                 elapsedProfileMs, night.profileOffsetSec);
    pid_set_occupied(night.occupied);
    on = true;
}

static float night_target(float offset);
static float warm_offset_locked();

static bool stop_locked() {
    bool wasRunning = on || night.running;
    on = false;
    thermal_alarm_arm(0);
    actuators_enable(false);
    pid_enable(false);
    if (scanOwned) ff_scan_stop();
    if (wasRunning) pump_clear_failure();
    warming = false;
    pending = false;
    activityMs = 0;
    pid_set_occupied(false);
    custom_profile_stop_session();
    pid_apply_target(pid_get_base_setpoint());
    // Invalidate the small run marker first. An interrupted checkpoint write
    // must not re-arm a session after the user has stopped it.
    bool stopped = storage_get_mode() == MODE_OFF || storage_set_mode(MODE_OFF);
    bool saved = true;
    if (night.running) {
        auto next = night;
        next.running = false;
        next.warmUntil = 0;
        next.warmSteps = 0;
        saved = storage_save_night(next);
        if (saved) night = next;
    }
    bool complete = recording_finish() && stopped && saved;
    if (wasRunning) {
        if (complete) sys_log_event("Sleep session stopped");
        else sys_log(LOG_ERROR, "Sleep session stopped with a storage error");
    }
    return complete;
}

void sleep_session_init() {
    hasNight = storage_load_night(night);
    timeoutMs = storage_get_auto_shutoff_hours() * 3600000UL;
    pending = hasNight && night.running && storage_get_mode() == MODE_ON && night.startedAt &&
              night.activityAt;
    if (!pending)
        stop_locked();
}

void sleep_session_tick() {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    uint32_t now = epochNow();
    if (pending) {
        if (!now)
            return; // Outputs stay off while waiting for a synchronized clock.
        const auto& s = night.settings;
        CustomProfile profile;
        custom_profile_get(&profile, s.profileIndex);
        ThermalAlarmConfig alarm;
        thermal_alarm_get(&alarm);
        if (night.shutoffMinutes == UINT32_MAX || !night.wakeEpoch) {
            auto next = night;
            next.shutoffMinutes = alarm.shutoffMinutes;
            next.wakeEpoch = scheduler_wake_epoch(night.startedAt, s.wakeHour, s.wakeMinute, next.shutoffMinutes);
            if (!storage_save_night(next)) return;
            night = next;
        }
        if (now < night.startedAt || now < night.activityAt || now < night.profileAt ||
            night.activityAt < night.startedAt ||
            (night.profileAt && night.profileAt < night.startedAt) ||
            now - night.startedAt > UINT32_MAX / 1000 || now - night.activityAt >= timeoutMs / 1000 ||
            (s.custom && (!profile.pointCount || (!night.preWarming && !night.profileAt))) ||
            (s.alarmEnabled && now >= uint64_t(night.wakeEpoch) +
                                          uint64_t(night.shutoffMinutes) * 60)) {
            stop_locked();
            return;
        }
        uint32_t elapsed = (now - night.startedAt) * 1000UL;
        uint32_t profileElapsed = night.profileAt ? (now - night.profileAt) * 1000UL : 0;
        startedMs = millis() - elapsed;
        profileMs = millis() - profileElapsed;
        activityMs = millis() - (now - night.activityAt) * 1000UL;
        recording_resume(night.startedAt, now - night.startedAt);
        warming = night.warmSteps && night.warmUntil > now && night.warmUntil - now <= warmthDurationMs / 1000;
        if (warming)
            warmMs = millis() - (warmthDurationMs - (night.warmUntil - now) * 1000);
        else {
            night.warmSteps = 0;
            night.warmUntil = 0;
        }
        apply_night(profileElapsed);
        pid_apply_target(night_target(warm_offset_locked()));
        pending = false;
        sys_log_event("Resumed sleep session after restart (%lu min elapsed)", (unsigned long)(elapsed / 60000));
    }
    if (!on) {
        if (night.running) stop_locked();
        return;
    }
    if (scanOwned) return;
    if (uint32_t(millis() - activityMs) >= timeoutMs || thermal_alarm_should_shutoff()) {
        stop_locked();
    } else if (night.running && !night.startedAt && now) {
        // The clock may synchronize after a session was started offline.
        auto next = night;
        next.startedAt = now - uint32_t(millis() - startedMs) / 1000;
        next.activityAt = now - uint32_t(millis() - activityMs) / 1000;
        next.profileAt = next.settings.custom && !next.preWarming
            ? now - uint32_t(millis() - profileMs) / 1000 : 0;
        uint32_t warmElapsed = uint32_t(millis() - warmMs);
        if (warming && warmElapsed < warmthDurationMs)
            next.warmUntil = now + (warmthDurationMs - warmElapsed + 999) / 1000;
        ThermalAlarmConfig alarm;
        thermal_alarm_get(&alarm);
        next.wakeEpoch = scheduler_wake_epoch(next.startedAt, next.settings.wakeHour, next.settings.wakeMinute, alarm.shutoffMinutes);
        if (recording_set_start_epoch(next.startedAt) && storage_save_night(next)) {
            night = next;
            thermal_alarm_arm(next.wakeEpoch);
        }
    }
}

void sleep_schedule_transition(const ScheduleEntry& entry, uint32_t occurrence) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (!on || scanOwned || night.settings.custom || occurrence < night.activityAt) return;
    auto next = night;
    next.rampFrom = pid_get_base_setpoint();
    next.rampStart = occurrence;
    next.rampSeconds = entry.transition == TRANSITION_RAMP ? entry.rampMinutes * 60U : 0;
    next.settings.target = entry.targetTemp;
    if (!storage_save_night(next)) return;
    night = next;
    pid_set_setpoint(night.rampSeconds ? night.rampFrom : entry.targetTemp);
}

static float night_target(float offset) {
    if (night.rampSeconds && !scanOwned && !night.settings.custom) {
        uint32_t now = epochNow();
        uint32_t elapsed = now > night.rampStart ? now - night.rampStart : 0;
        float fraction = std::min(elapsed, night.rampSeconds) / float(night.rampSeconds);
        pid_set_setpoint(night.rampFrom + fraction * (night.settings.target - night.rampFrom));
        if (elapsed >= night.rampSeconds) night.rampSeconds = 0;
    }
    if (scanOwned) return scanTarget;
    float alarm = thermal_alarm_get_target();
    if (!isnan(alarm))
        return alarm;
    float profile = custom_profile_get_target();
    return (isnan(profile) ? pid_get_base_setpoint() : profile) + offset;
}

static uint32_t warm_seconds_locked() {
    uint32_t elapsed = millis() - warmMs;
    if (warming && elapsed >= warmthDurationMs) {
        warming = false;
        night.warmSteps = 0;
        night.warmUntil = 0;
    }
    return warming ? (warmthDurationMs - elapsed + 999) / 1000 : 0;
}

static float warm_offset_locked() {
    return warm_seconds_locked() ? night.warmSteps * 0.5f : 0.0f;
}

void sleep_control_tick(float waterTemp) {
    float safeLo, safeHi;
    temp_safety_get_limits(&safeLo, &safeHi);
    if (!(waterTemp >= safeLo && waterTemp <= safeHi)) {
        actuators_enable(false);
        pid_enable(false);
        return;
    }
    // Wait briefly for normal NVS edits, but shut down instead of holding stale duty during a flash stall.
    std::unique_lock<std::timed_mutex> guard(nightLock, std::chrono::milliseconds(100));
    if (!guard.owns_lock() || !on) {
        actuators_enable(false);
        pid_enable(false);
        return;
    }
    pid_apply_target(night_target(warm_offset_locked()));
    pump_set(true);
    actuators_enable(true);
    if (!pump_flow_permitted()) {
        peltier_set_power(0);
        pid_enable(false);
        return;
    }
    pid_enable(true);
    peltier_set_power(static_cast<int16_t>(pid_compute(waterTemp)));
}

bool sleep_start(const SleepSettings& s, bool inBed) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (on || pending || scanOwned)
        return false;
    CustomProfile profile;
    custom_profile_get(&profile, s.profileIndex);
    if (s.custom && !profile.pointCount)
        return false;
    SleepCheckpoint next;
    next.settings = s;
    next.running = true;
    next.preWarming = s.custom && s.preWarm;
    next.occupied = inBed && !next.preWarming;
    next.startedAt = next.activityAt = epochNow();
    ThermalAlarmConfig alarm;
    thermal_alarm_get(&alarm);
    if (s.preMinutes > ALARM_MAX_MINUTES || s.wakeHour > 23 || s.wakeMinute > 59 ||
        !isfinite(s.target) || !isfinite(s.alarmTarget)) return false;
    next.shutoffMinutes = alarm.shutoffMinutes;
    next.wakeEpoch = scheduler_wake_epoch(next.startedAt, s.wakeHour, s.wakeMinute, alarm.shutoffMinutes);
    next.profileAt = next.preWarming ? 0 : next.startedAt;
    if ((storage_get_mode() != MODE_OFF && !storage_set_mode(MODE_OFF)) ||
        !storage_set_thermal_alarm(s.wakeHour, s.wakeMinute, s.alarmTarget, s.alarmEnabled) ||
        !storage_set_alarm_timings(s.preMinutes, next.shutoffMinutes) ||
        !storage_save_night(next) || !storage_set_mode(MODE_ON))
        return false;
    night = next;
    hasNight = true;
    startedMs = profileMs = millis();
    activityMs = startedMs;
    pump_clear_failure();
    apply_night(0);
    // Even a session stopped before the next history tick has a timestamped sample.
    pid_apply_target(night_target(0));
    recording_start(next.startedAt);
    ActuatorState outputs = actuators_get_state();
    TempHistoryEntry first{temperature_get_cached(),     pid_get_setpoint(),
                           temperature_get_ambient(),    outputs.peltierDuty,
                           uint8_t(outputs.peltierMode), uint8_t(inBed && !night.preWarming)};
    recording_sample(temp_history_pack(first));
    if (s.custom) sys_log_event("Sleep session started with profile %u", unsigned(s.profileIndex));
    else sys_log_event("Sleep session started at %.1f C", s.target);
    return true;
}

bool sleep_stop() {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    return stop_locked();
}

bool sleep_set_alarm(const ThermalAlarmConfig& alarm) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if ((!on && !pending) || scanOwned) return thermal_alarm_set(&alarm);
    if (!thermal_alarm_valid(alarm)) return false;
    auto next = night;
    auto& s = next.settings;
    if (s.wakeHour != alarm.hour || s.wakeMinute != alarm.minute || !next.wakeEpoch)
        next.wakeEpoch = scheduler_wake_epoch(epochNow(), alarm.hour, alarm.minute, alarm.shutoffMinutes);
    s.alarmEnabled = alarm.enabled;
    s.wakeHour = alarm.hour;
    s.wakeMinute = alarm.minute;
    next.shutoffMinutes = alarm.shutoffMinutes;
    s.preMinutes = alarm.rampMinutes;
    s.alarmTarget = alarm.targetTemp;
    if (!storage_set_thermal_alarm(alarm.hour, alarm.minute, alarm.targetTemp, alarm.enabled) ||
        !storage_set_alarm_timings(alarm.rampMinutes, alarm.shutoffMinutes) ||
        !storage_save_night(next)) return false;
    night = next;
    thermal_alarm_set(&alarm, false, on ? next.wakeEpoch : 0);
    if (on && s.custom) custom_profile_start_session(true, night.preWarming, s.wakeHour * 60 + s.wakeMinute,
                                                     uint32_t(millis() - profileMs), night.profileOffsetSec);
    return true;
}

bool sleep_set_occupied(bool occupied, bool startProfile) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (!on || !night.running)
        return false;
    SleepCheckpoint next = night;
    next.occupied = occupied;
    if (startProfile && night.preWarming) {
        next.profileAt = epochNow();
        next.preWarming = false;
    }
    if (!storage_save_night(next))
        return false;
    if (startProfile && night.preWarming) {
        profileMs = millis();
        custom_profile_end_prewarm();
    }
    night = next;
    pid_set_occupied(occupied);
    return true;
}

static void refresh_profile_locked() {
    const auto& s = night.settings;
    custom_profile_start_session(s.custom, night.preWarming, s.wakeHour * 60 + s.wakeMinute,
                                 uint32_t(millis() - profileMs), night.profileOffsetSec);
    pid_apply_target(night_target(warm_offset_locked()));
}

AlarmShiftResult sleep_shift_alarm(bool later) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (!on || !night.running || scanOwned || !night.settings.alarmEnabled)
        return AlarmShiftResult::Unavailable;

    auto next = night;
    const int deltaMinutes = later ? 15 : -15;
    int minutes;
    if (next.wakeEpoch) {
        const uint32_t now = epochNow();
        if (!now) return AlarmShiftResult::Unavailable;
        // Move the scheduled occurrence, including when it crosses midnight or a DST change.
        const int64_t shifted = int64_t(next.wakeEpoch) + deltaMinutes * 60;
        if (shifted <= now) return AlarmShiftResult::Past;
        if (shifted >= UINT32_MAX) return AlarmShiftResult::Unavailable;
        const time_t wake = shifted;
        tm local{};
        if (!localtime_r(&wake, &local)) return AlarmShiftResult::Unavailable;
        next.wakeEpoch = shifted;
        minutes = local.tm_hour * 60 + local.tm_min;
    } else {
        // An offline session has a local wake time until the clock synchronizes.
        minutes = (next.settings.wakeHour * 60 + next.settings.wakeMinute + deltaMinutes + 1440) % 1440;
    }
    next.settings.wakeHour = minutes / 60;
    next.settings.wakeMinute = minutes % 60;
    if (!storage_save_night(next)) return AlarmShiftResult::SaveFailed;

    night = next;
    ThermalAlarmConfig alarm;
    thermal_alarm_get(&alarm);
    alarm.hour = next.settings.wakeHour;
    alarm.minute = next.settings.wakeMinute;
    thermal_alarm_set(&alarm, false, next.wakeEpoch);
    refresh_profile_locked();
    return AlarmShiftResult::Shifted;
}

bool sleep_set_profile(bool custom, uint8_t index, float target) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (!on || !night.running) return false;
    auto next = night;
    if (custom) {
        CustomProfile profile;
        custom_profile_get(&profile, index);
        if (index >= MAX_PROFILES || !profile.pointCount) return false;
        next.settings.profileIndex = index;
    } else if (!isnan(target)) {
        float lo, hi;
        pid_get_temp_limits(&lo, &hi);
        if (!isfinite(target) || target < lo || target > hi) return false;
        next.settings.target = target;
    } else if (night.settings.custom) {
        float current = custom_profile_get_target();
        if (isfinite(current)) {
            float lo, hi;
            pid_get_temp_limits(&lo, &hi);
            next.settings.target = constrain(current, lo, hi);
        }
    }
    bool start = custom && !night.settings.custom;
    if (start || !custom) {
        next.preWarming = false;
        next.profileAt = start ? epochNow() : 0;
        next.profileOffsetSec = 0;
    }
    next.rampSeconds = 0;
    next.settings.custom = custom;
    uint32_t nowMs = millis();
    if (!storage_save_night(next)) return false;
    night = next;
    if (start) profileMs = nowMs;
    if (custom && custom_profile_get_active() != index) custom_profile_set_active(index);
    if (!custom) pid_set_setpoint(next.settings.target);
    refresh_profile_locked();
    return true;
}

bool sleep_shift_profile_minutes(int32_t deltaMinutes) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (!on || !night.running || !night.settings.custom || night.preWarming ||
        !deltaMinutes || deltaMinutes < -1440 || deltaMinutes > 1440) return false;
    int32_t raw = uint32_t(millis() - profileMs) / 1000;
    int32_t shifted = raw + night.profileOffsetSec + deltaMinutes * 60;
    auto next = night;
    next.profileOffsetSec = constrain(shifted, 0, 86400) - raw;
    if (next.profileOffsetSec == night.profileOffsetSec) return true;
    if (!storage_save_night(next)) return false;
    night = next;
    refresh_profile_locked();
    sys_log_event("Profile shifted by %d min", int(deltaMinutes));
    return true;
}

bool sleep_adjust_warm(int8_t deltaSteps) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (!on || !night.running || deltaSteps < -20 || deltaSteps > 20 ||
        (deltaSteps && thermal_alarm_is_active())) return false;
    auto next = night;
    int steps = warm_offset_locked() != 0 ? night.warmSteps : 0;
    next.warmSteps = deltaSteps ? constrain(steps + deltaSteps, -20, 20) : 0;
    uint32_t now = epochNow();
    next.warmUntil = next.warmSteps && now ? now + warmthDurationMs / 1000 : 0;
    if (!storage_save_night(next)) return false;
    night = next;
    warming = next.warmSteps != 0;
    warmMs = millis();
    pid_apply_target(night_target(warm_offset_locked()));
    return true;
}

bool sleep_set_warm(bool enabled) {
    return sleep_adjust_warm(enabled ? 1 : 0);
}

float sleep_warm_offset() {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    return warm_offset_locked();
}

uint32_t sleep_warm_seconds() {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    return warm_seconds_locked();
}

bool sleep_waiting_for_clock() {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    return pending;
}

void sleep_note_activity(float target) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    activityMs = millis();
    if (on && night.running) {
        night.rampSeconds = 0;
        if (!night.settings.custom)
            night.settings.target = target;
        night.activityAt = epochNow();
        storage_save_night(night);
    }
}

OperatingMode sleep_mode() {
    return on ? MODE_ON : MODE_OFF;
}
bool sleep_set_scan_active(bool active) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (!active && !scanOwned) return true;
    if (active && (on || pending || night.running || scanOwned)) return false;
    if (active) scanTarget = pid_get_base_setpoint();
    scanOwned = active;
    if (active)
        activityMs = millis();
    on = active;
    if (!on) {
        actuators_enable(false);
        pid_enable(false);
        pid_apply_target(pid_get_base_setpoint());
        warming = false;
        night.warmSteps = 0;
        night.warmUntil = 0;
        activityMs = 0;
        pid_set_occupied(false);
    }
    return true;
}
bool sleep_scan_target(float target) {
    std::lock_guard<std::timed_mutex> guard(nightLock);
    if (!scanOwned || !on) return false;
    scanTarget = target;
    activityMs = millis();
    return true;
}
unsigned long sleep_last_activity_ms() {
    return activityMs;
}
unsigned long sleep_auto_off_ms() {
    return timeoutMs;
}
void sleep_set_auto_off_ms(unsigned long value) {
    timeoutMs = value;
}
