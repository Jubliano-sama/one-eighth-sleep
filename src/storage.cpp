#include "storage.h"
#include "config.h"
#include "sys_log.h"
#include <Preferences.h>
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

void storage_set_pid_gains(float kp, float ki, float kd) {
    prefs.putFloat("pid_kp", kp);
    prefs.putFloat("pid_ki", ki);
    prefs.putFloat("pid_kd", kd);
}

void storage_get_pid_gains(float* kp, float* ki, float* kd) {
    if (kp) *kp = prefs.getFloat("pid_kp", PID_KP);
    if (ki) *ki = prefs.getFloat("pid_ki", PID_KI);
    if (kd) *kd = prefs.getFloat("pid_kd", PID_KD);
}

void storage_set_target_temp(float temp) {
    prefs.putFloat("target_temp", temp);
}

float storage_get_target_temp(void) {
    return prefs.getFloat("target_temp", TEMP_DEFAULT_TARGET);
}

void storage_set_mode(uint8_t mode) {
    prefs.putUChar("mode", mode);
}

uint8_t storage_get_mode(void) {
    return prefs.getUChar("mode", 0);
}

void storage_set_schedule(const ScheduleEntry* entries, size_t count) {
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
    serializeJson(doc, json);
    prefs.putString("schedule", json);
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

void storage_set_thermal_alarm(uint8_t hour, uint8_t minute, float targetTemp, bool enabled) {
    prefs.putUChar("alarm_h", hour);
    prefs.putUChar("alarm_m", minute);
    prefs.putFloat("alarm_t", targetTemp);
    prefs.putBool("alarm_en", enabled);
}

void storage_get_thermal_alarm(uint8_t* hour, uint8_t* minute, float* targetTemp, bool* enabled) {
    if (hour) *hour = prefs.getUChar("alarm_h", 7);
    if (minute) *minute = prefs.getUChar("alarm_m", 0);
    if (targetTemp) *targetTemp = prefs.getFloat("alarm_t", 28.0f);
    if (enabled) *enabled = prefs.getBool("alarm_en", false);
}

void storage_set_timezone(const char* tz) {
    prefs.putString("timezone", tz);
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

void storage_set_custom_profile(const CustomProfile* profile, uint8_t index) {
    if (index >= MAX_PROFILES) return;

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
    prefs.putString(key, json);

    sys_log(LOG_INFO, "Storage: profile %d '%s' saved: %d pts", index, profile->name, profile->pointCount);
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

void storage_set_pump_safety_bypass(bool bypass) {
    prefs.putBool("pump_bypass", bypass);
}

bool storage_get_pump_safety_bypass(void) {
    return prefs.getBool("pump_bypass", false);
}

void storage_set_peltier_swapped(bool swapped) {
    prefs.putBool("pelt_swap", swapped);
}

bool storage_get_peltier_swapped(void) {
    return prefs.getBool("pelt_swap", false);
}

void storage_factory_reset(void) {
    prefs.clear();
    sys_log(LOG_INFO, "Factory reset complete");
}

void storage_set_pump_runoff_ms(uint32_t ms) {
    prefs.putUInt("pump_runoff", ms);
}

uint32_t storage_get_pump_runoff_ms(void) {
    return prefs.getUInt("pump_runoff", PUMP_RUNOFF_MS);
}

void storage_set_auto_shutoff_hours(uint8_t hours) {
    prefs.putUChar("auto_shutoff_h", hours);
}

uint8_t storage_get_auto_shutoff_hours(void) {
    return prefs.getUChar("auto_shutoff_h", 12);
}

void storage_set_alarm_timings(uint8_t rampMinutes, uint8_t shutoffMinutes) {
    prefs.putUChar("alarm_ramp", rampMinutes);
    prefs.putUChar("alarm_shutoff", shutoffMinutes);
}

void storage_get_alarm_timings(uint8_t* rampMinutes, uint8_t* shutoffMinutes) {
    if (rampMinutes) *rampMinutes = prefs.getUChar("alarm_ramp", THERMAL_ALARM_RAMP_MINUTES);
    if (shutoffMinutes) *shutoffMinutes = prefs.getUChar("alarm_shutoff", THERMAL_ALARM_SHUTOFF_MINUTES);
}

void storage_set_alarm_pin(bool enabled, uint16_t durationSec) {
    prefs.putBool("alarm_pin_en", enabled);
    prefs.putUShort("alarm_pin_dur", durationSec);
}

void storage_get_alarm_pin(bool* enabled, uint16_t* durationSec) {
    if (enabled) *enabled = prefs.getBool("alarm_pin_en", false);
    if (durationSec) *durationSec = prefs.getUShort("alarm_pin_dur", 60);
}

void storage_set_temp_limits(float minTemp, float maxTemp) {
    prefs.putFloat("temp_min", minTemp);
    prefs.putFloat("temp_max", maxTemp);
}

void storage_get_temp_limits(float* minTemp, float* maxTemp) {
    if (minTemp) *minTemp = prefs.getFloat("temp_min", TEMP_MIN);
    if (maxTemp) *maxTemp = prefs.getFloat("temp_max", TEMP_MAX);
}

void storage_set_switchover(float threshold) {
    prefs.putFloat("switchover", threshold);
}

float storage_get_switchover(void) {
    return prefs.getFloat("switchover", 2.5f);
}

void storage_set_feedforward(float heatGain, float coolGain) {
    prefs.putFloat("ff_heat", heatGain);
    prefs.putFloat("ff_cool", coolGain);
    prefs.remove("ff_gain");  // Remove legacy single-gain key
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

void storage_set_ambient(float temp) {
    prefs.putFloat("ambient", temp);
}

float storage_get_ambient(void) {
    return prefs.getFloat("ambient", 20.0f);
}

void storage_set_integral_clamp(float clamp) {
    prefs.putFloat("i_clamp", clamp);
}

float storage_get_integral_clamp(void) {
    return prefs.getFloat("i_clamp", 0.3f);
}

void storage_set_body_heat(float offset) {
    prefs.putFloat("body_heat", offset);
}

float storage_get_body_heat(void) {
    return prefs.getFloat("body_heat", 14.0f);
}

void storage_set_sensor_role(uint8_t role, const uint8_t* address) {
    const char* key = (role == 1) ? "sens_pri" : "sens_amb";
    prefs.putBytes(key, address, 8);
}

bool storage_get_sensor_role(uint8_t role, uint8_t* address) {
    const char* key = (role == 1) ? "sens_pri" : "sens_amb";
    size_t len = prefs.getBytes(key, address, 8);
    return (len == 8);
}
