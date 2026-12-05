#include "storage.h"
#include "config.h"
#include "pid.h"
#include "temp_safety.h"
#include "sys_log.h"
#include <Preferences.h>
#include <mutex>
static std::mutex curveLock;
#include <ArduinoJson.h>

static Preferences prefs;

void storage_init(void) {
    prefs.begin(NVS_NAMESPACE, false);
    sys_log(LOG_INFO, "Storage initialized");
}

void storage_set_wifi_credentials(const char* ssid, const char* password) {
    prefs.putString("wifi_ssid", ssid);
    prefs.putString("wifi_pass", password);
}

void storage_get_wifi_credentials(char* ssid, char* password, size_t maxLen) {
    String s = prefs.getString("wifi_ssid", "");
    String p = prefs.getString("wifi_pass", "");
    strncpy(ssid, s.c_str(), maxLen - 1);
    ssid[maxLen - 1] = '\0';
    strncpy(password, p.c_str(), maxLen - 1);
    password[maxLen - 1] = '\0';
}

void storage_clear_wifi_credentials(void) {
    prefs.remove("wifi_ssid");
    prefs.remove("wifi_pass");
}

bool storage_set_pid_gains(float kp, float ki, float kd) {
    return prefs.putFloat("pid_kp", kp) == sizeof(float) &&
           prefs.putFloat("pid_ki", ki) == sizeof(float) &&
           prefs.putFloat("pid_kd", kd) == sizeof(float);
}

void storage_get_pid_gains(float* kp, float* ki, float* kd) {
    if (kp) {
        float value = prefs.getFloat("pid_kp", PID_KP);
        *kp = pid_gain_valid(value) ? value : PID_KP;
    }
    if (ki) {
        float value = prefs.getFloat("pid_ki", PID_KI);
        *ki = pid_gain_valid(value) ? value : PID_KI;
    }
    if (kd) {
        float value = prefs.getFloat("pid_kd", PID_KD);
        *kd = pid_gain_valid(value) ? value : PID_KD;
    }
}

void storage_set_target_temp(float temp) {
    prefs.putFloat("target_temp", temp);
}

float storage_get_target_temp(void) {
    return prefs.getFloat("target_temp", TEMP_DEFAULT_TARGET);
}

bool storage_set_mode(uint8_t mode) {
    if (prefs.putUChar("mode", mode) == 1) return true;
    return mode == 0 && prefs.remove("mode");
}

uint8_t storage_get_mode(void) {
    return prefs.getUChar("mode", 0);
}

bool storage_set_schedule(const ScheduleEntry* entries, size_t count) {
    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();

    for (size_t i = 0; i < count; i++) {
        JsonObject obj = arr.add<JsonObject>();
        obj["en"] = entries[i].enabled;
        obj["dm"] = entries[i].dayMask;
        obj["h"] = entries[i].hour;
        obj["m"] = entries[i].minute;
        obj["t"] = entries[i].targetTemp;
        obj["tr"] = (int)entries[i].transition;
        obj["rm"] = entries[i].rampMinutes;
    }

    String json;
    const size_t expected = measureJson(doc);
    return !doc.overflowed() && expected && serializeJson(doc, json) == expected &&
           json.length() == expected && prefs.putString("schedule", json) == expected;
}

size_t storage_get_schedule(ScheduleEntry* entries, size_t maxCount) {
    String json = prefs.getString("schedule", "[]");

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, json);
    if (err) {
        sys_log(LOG_ERROR, "Storage: schedule parse error: %s", err.c_str());
        return 0;
    }

    JsonArray arr = doc.as<JsonArray>();
    size_t count = 0;

    for (JsonObject obj : arr) {
        if (count >= maxCount) break;

        entries[count].enabled = obj["en"] | false;
        entries[count].dayMask = obj["dm"] | 0;
        entries[count].hour = obj["h"] | 0;
        entries[count].minute = obj["m"] | 0;
        entries[count].targetTemp = obj["t"] | TEMP_DEFAULT_TARGET;
        entries[count].transition = (TransitionMode)(obj["tr"] | 0);
        entries[count].rampMinutes = obj["rm"] | 0;
        count++;
    }

    return count;
}

bool storage_set_thermal_alarm(uint8_t hour, uint8_t minute, float targetTemp, bool enabled) {
    return prefs.putUChar("alarm_h", hour) == 1 &&
           prefs.putUChar("alarm_m", minute) == 1 &&
           prefs.putFloat("alarm_t", targetTemp) == sizeof(float) &&
           prefs.putBool("alarm_en", enabled) == 1;
}

void storage_get_thermal_alarm(uint8_t* hour, uint8_t* minute, float* targetTemp, bool* enabled) {
    if (hour) *hour = prefs.getUChar("alarm_h", 7);
    if (minute) *minute = prefs.getUChar("alarm_m", 0);
    if (targetTemp) *targetTemp = prefs.getFloat("alarm_t", 28.0f);
    if (enabled) *enabled = prefs.getBool("alarm_en", false);
}

bool storage_set_timezone(const char* tz) {
    return prefs.putString("timezone", tz) == strlen(tz);
}

void storage_get_timezone(char* tz, size_t maxLen) {
    String tzStr = prefs.getString("timezone", "UTC0");
    strncpy(tz, tzStr.c_str(), maxLen - 1);
    tz[maxLen - 1] = '\0';
}

// Default profile names
static const char* defaultProfileNames[MAX_PROFILES] = {
    "Profile 1", "Profile 2", "Profile 3", "Profile 4", "Profile 5"
};

bool storage_set_custom_profile(const CustomProfile* profile, uint8_t index) {
    if (index >= MAX_PROFILES) return false;

    JsonDocument doc;

    doc["name"] = profile->name;
    doc["enabled"] = profile->enabled;
    doc["mode"] = (int)profile->mode;
    doc["bedtimeH"] = profile->bedtimeHour;
    doc["bedtimeM"] = profile->bedtimeMinute;
    doc["wakeH"] = profile->wakeHour;
    doc["wakeM"] = profile->wakeMinute;

    JsonArray points = doc["points"].to<JsonArray>();
    for (uint8_t i = 0; i < profile->pointCount && i < MAX_PROFILE_POINTS; i++) {
        JsonObject pt = points.add<JsonObject>();
        pt["t"] = profile->points[i].timeValue;
        pt["temp"] = profile->points[i].targetTemp;
    }

    String json;
    serializeJson(doc, json);

    char key[16];
    snprintf(key, sizeof(key), "profile%d", index);
    if (doc.overflowed() || !json.length() || json.length() != measureJson(doc) ||
        prefs.putString(key, json) != json.length()) return false;

    sys_log(LOG_INFO, "Storage: profile %d '%s' saved: %d pts", index, profile->name, profile->pointCount);
    return true;
}

void storage_get_custom_profile(CustomProfile* profile, uint8_t index) {
    if (index >= MAX_PROFILES) index = 0;

    // Set defaults
    strncpy(profile->name, defaultProfileNames[index], PROFILE_NAME_LEN - 1);
    profile->name[PROFILE_NAME_LEN - 1] = '\0';
    profile->enabled = false;
    profile->mode = PROFILE_MODE_ELAPSED;
    profile->pointCount = 0;
    profile->bedtimeHour = 22;
    profile->bedtimeMinute = 0;
    profile->wakeHour = 7;
    profile->wakeMinute = 0;

    char key[16];
    snprintf(key, sizeof(key), "profile%d", index);
    String json = prefs.getString(key, "");

    // Try legacy key for index 0
    if (json.length() == 0 && index == 0) {
        json = prefs.getString("profile", "");
    }

    if (json.length() == 0) {
        // Default "Sleep Cycle" profile for index 0
        if (index == 0) {
            strncpy(profile->name, "Sleep Cycle", PROFILE_NAME_LEN - 1);
            profile->mode = PROFILE_MODE_ELAPSED;
            profile->pointCount = 6;
            // 0h: 30°C (bedtime neutral)
            profile->points[0] = {0, 30.0f};
            // 0.5h: 28.5°C (initial cooldown)
            profile->points[1] = {30, 28.5f};
            // 1.5h: 26°C (deep sleep trough)
            profile->points[2] = {90, 26.0f};
            // 3.5h: 26°C (sustain deep sleep)
            profile->points[3] = {210, 26.0f};
            // 5h: 29.5°C (REM/light transition)
            profile->points[4] = {300, 29.5f};
            // 7h: 30.5°C (REM buffer, holds indefinitely until thermal alarm)
            profile->points[5] = {420, 30.5f};
        }
        return;
    }

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, json);
    if (err) {
        sys_log(LOG_ERROR, "Storage: profile %d parse error: %s", index, err.c_str());
        return;
    }

    if (doc["name"].is<const char*>()) {
        strncpy(profile->name, doc["name"] | defaultProfileNames[index], PROFILE_NAME_LEN - 1);
        profile->name[PROFILE_NAME_LEN - 1] = '\0';
    }
    profile->enabled = doc["enabled"] | false;
    profile->mode = (ProfileMode)(doc["mode"] | 0);
    profile->bedtimeHour = doc["bedtimeH"] | 22;
    profile->bedtimeMinute = doc["bedtimeM"] | 0;
    profile->wakeHour = doc["wakeH"] | 7;
    profile->wakeMinute = doc["wakeM"] | 0;

    JsonArray points = doc["points"].as<JsonArray>();
    profile->pointCount = 0;
    for (JsonObject pt : points) {
        if (profile->pointCount >= MAX_PROFILE_POINTS) break;
        profile->points[profile->pointCount].timeValue = pt["t"] | 0;
        profile->points[profile->pointCount].targetTemp = pt["temp"] | TEMP_DEFAULT_TARGET;
        profile->pointCount++;
    }
}

void storage_set_active_profile_index(uint8_t index) {
    if (index >= MAX_PROFILES) index = 0;
    prefs.putUChar("actprof", index);
}

uint8_t storage_get_active_profile_index(void) {
    return prefs.getUChar("actprof", 0);
}

bool storage_set_pump_safety_bypass(bool bypass) {
    return prefs.putBool("pump_bypass", bypass) == 1;
}

bool storage_get_pump_safety_bypass(void) {
    return prefs.getBool("pump_bypass", false);
}

bool storage_set_peltier_swapped(bool swapped) {
    return prefs.putBool("pelt_swap", swapped) == 1;
}

bool storage_get_peltier_swapped(void) {
    return prefs.getBool("pelt_swap", false);
}

bool storage_save_ff_curve(const String& json) {
    std::lock_guard<std::mutex> guard(curveLock);
    return json.length() && prefs.putString("ff_curve", json) == json.length();
}
String storage_load_ff_curve() {
    std::lock_guard<std::mutex> guard(curveLock);
    return prefs.getString("ff_curve", "");
}
bool storage_factory_reset(void) {
    std::lock_guard<std::mutex> guard(curveLock);
    if (!prefs.clear()) return false;
    sys_log(LOG_INFO, "Factory reset complete");
    return true;
}

bool storage_set_pump_runoff_ms(uint32_t ms) {
    return prefs.putUInt("pump_runoff", ms) == sizeof(uint32_t);
}

uint32_t storage_get_pump_runoff_ms(void) {
    return prefs.getUInt("pump_runoff", PUMP_RUNOFF_MS);
}

bool storage_set_auto_shutoff_hours(uint8_t hours) {
    return prefs.putUChar("auto_shutoff_h", hours) == 1;
}

uint8_t storage_get_auto_shutoff_hours(void) {
    return prefs.getUChar("auto_shutoff_h", 12);
}

bool storage_set_alarm_timings(uint32_t rampMinutes, uint32_t shutoffMinutes) {
    return prefs.putUInt("alarm_ramp_m", rampMinutes) == sizeof(uint32_t) &&
           prefs.putUInt("alarm_off_m", shutoffMinutes) == sizeof(uint32_t);
}

void storage_get_alarm_timings(uint32_t* rampMinutes, uint32_t* shutoffMinutes) {
    uint32_t ramp = prefs.getUInt("alarm_ramp_m", UINT32_MAX);
    uint32_t shutoff = prefs.getUInt("alarm_off_m", UINT32_MAX);

    if (ramp == UINT32_MAX) {
        ramp = prefs.getUChar("alarm_ramp", THERMAL_ALARM_RAMP_MINUTES);
    }
    if (shutoff == UINT32_MAX) {
        shutoff = prefs.getUChar("alarm_shutoff", THERMAL_ALARM_SHUTOFF_MINUTES);
    }

    if (rampMinutes) *rampMinutes = std::min(ramp, ALARM_MAX_MINUTES);
    if (shutoffMinutes) *shutoffMinutes = std::min(shutoff, ALARM_MAX_MINUTES);
}

bool storage_set_alarm_pin(bool enabled, uint16_t durationSec) {
    return prefs.putBool("alarm_pin_en", enabled) == 1 &&
           prefs.putUShort("alarm_pin_dur", durationSec) == sizeof(uint16_t);
}

void storage_get_alarm_pin(bool* enabled, uint16_t* durationSec) {
    if (enabled) *enabled = prefs.getBool("alarm_pin_en", false);
    if (durationSec) *durationSec = prefs.getUShort("alarm_pin_dur", 60);
}

bool storage_set_temp_limits(float minTemp, float maxTemp) {
    return prefs.putFloat("temp_min", minTemp) == sizeof(float) &&
           prefs.putFloat("temp_max", maxTemp) == sizeof(float);
}

void storage_get_temp_limits(float* minTemp, float* maxTemp) {
    float lo = prefs.getFloat("temp_min", TEMP_MIN);
    float hi = prefs.getFloat("temp_max", TEMP_MAX);
    if (!temp_safety_limits_valid(lo, hi)) { lo = TEMP_MIN; hi = TEMP_MAX; }
    float safeLo, safeHi;
    storage_get_safety_temp_limits(&safeLo, &safeHi);
    lo = std::max(lo, safeLo);
    hi = std::min(hi, safeHi);
    if (lo >= hi) { lo = safeLo; hi = safeHi; }
    if (minTemp) *minTemp = lo;
    if (maxTemp) *maxTemp = hi;
}

bool storage_set_safety_temp_limits(float minTemp, float maxTemp) {
    return prefs.putFloat("safe_min", minTemp) == sizeof(float) &&
           prefs.putFloat("safe_max", maxTemp) == sizeof(float);
}

void storage_get_safety_temp_limits(float* minTemp, float* maxTemp) {
    float lo = prefs.getFloat("safe_min", TEMP_SAFE_MIN);
    float hi = prefs.getFloat("safe_max", TEMP_SAFE_MAX);
    if (!temp_safety_limits_valid(lo, hi)) { lo = TEMP_SAFE_MIN; hi = TEMP_SAFE_MAX; }
    if (minTemp) *minTemp = lo;
    if (maxTemp) *maxTemp = hi;
}

bool storage_set_switchover(float threshold) {
    return prefs.putFloat("switchover", threshold) == sizeof(float);
}

float storage_get_switchover(void) {
    return prefs.getFloat("switchover", 2.5f);
}

bool storage_set_feedforward(float heatGain, float coolGain) {
    return prefs.putFloat("ff_heat", heatGain) == sizeof(float) &&
           prefs.putFloat("ff_cool", coolGain) == sizeof(float) &&
           (!prefs.isKey("ff_gain") || prefs.remove("ff_gain"));
}

void storage_get_feedforward(float* heatGain, float* coolGain) {
    // Migrate from old single-gain key if present
    float legacy = prefs.getFloat("ff_gain", -1.0f);
    if (legacy >= 0.0f) {
        if (heatGain) *heatGain = legacy;
        if (coolGain) *coolGain = legacy;
        return;
    }
    if (heatGain) *heatGain = prefs.getFloat("ff_heat", 0.0f);
    if (coolGain) *coolGain = prefs.getFloat("ff_cool", 0.0f);
}

bool storage_set_ambient(float temp) {
    return prefs.putFloat("ambient", temp) == sizeof(float);
}

float storage_get_ambient(void) {
    return prefs.getFloat("ambient", 20.0f);
}

bool storage_set_integral_clamp(float clamp) {
    return prefs.putFloat("i_clamp", clamp) == sizeof(float);
}

float storage_get_integral_clamp(void) {
    return prefs.getFloat("i_clamp", 0.3f);
}

bool storage_set_body_heat(float offset) {
    return prefs.putFloat("body_heat", offset) == sizeof(float);
}

float storage_get_body_heat(void) {
    return prefs.getFloat("body_heat", 14.0f);
}

void storage_set_sensor_role(uint8_t role, const uint8_t* address) {
    const char* key = (role == 1) ? "sens_pri" : "sens_amb";
    if (role == 1 || role == 2) prefs.putBytes(key, address, 8);
}

void storage_clear_sensor_role(uint8_t role) {
    if (role == 1 || role == 2) prefs.remove(role == 1 ? "sens_pri" : "sens_amb");
}

bool storage_get_sensor_role(uint8_t role, uint8_t* address) {
    const char* key = (role == 1) ? "sens_pri" : "sens_amb";
    size_t len = prefs.getBytes(key, address, 8);
    return (len == 8);
}

bool storage_load_night(SleepCheckpoint& night) {
    SleepCheckpoint saved;
    // V1 ends after the three flags and their trailing alignment byte.
    const bool legacy = !prefs.isKey("night_v2");
    const char* key = legacy ? "night_v1" : "night_v2";
    const size_t size = prefs.getBytesLength(key);
    if (legacy ? size != offsetof(SleepCheckpoint, profileOffsetSec) :
        (size != offsetof(SleepCheckpoint, wakeEpoch) && size != sizeof(saved))) return false;
    if (prefs.getBytes(key, &saved, size) != size ||
        saved.version != (legacy ? 1u : 2u) || saved.warmSteps < -20 || saved.warmSteps > 20 ||
        saved.profileOffsetSec < -int32_t(UINT32_MAX / 1000) || saved.profileOffsetSec > 86400 || saved.settings.profileIndex >= MAX_PROFILES ||
        saved.rampSeconds > 255U * 60 || !isfinite(saved.rampFrom) ||
        (saved.shutoffMinutes != UINT32_MAX && saved.shutoffMinutes > ALARM_MAX_MINUTES) ||
        saved.settings.preMinutes > ALARM_MAX_MINUTES || saved.settings.wakeHour > 23 || saved.settings.wakeMinute > 59 ||
        !isfinite(saved.settings.target) || !isfinite(saved.settings.alarmTarget)) return false;
    if (legacy) {
        saved.version = 2;
        saved.warmSteps = saved.warmUntil ? 1 : 0;
    }
    night = saved;
    return true;
}

bool storage_save_night(const SleepCheckpoint& night) {
    return prefs.putBytes("night_v2", &night, sizeof(night)) == sizeof(night);
}
