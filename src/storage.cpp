#include "storage.h"
#include "config.h"
#include <Preferences.h>
#include <ArduinoJson.h>

static Preferences prefs;

void storage_init(void) {
    prefs.begin(NVS_NAMESPACE, false);
    Serial.println("[Storage] Initialized");
}

void storage_set_wifi_credentials(const char* ssid, const char* password) {
    prefs.putString("wifi_ssid", ssid);
    prefs.putString("wifi_pass", password);
}

void storage_get_wifi_credentials(char* ssid, char* password, size_t maxLen) {
    String s = prefs.getString("wifi_ssid", "");
    String p = prefs.getString("wifi_pass", "");
    strncpy(ssid, s.c_str(), maxLen - 1);
    strncpy(password, p.c_str(), maxLen - 1);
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
        Serial.printf("[Storage] Schedule parse error: %s\n", err.c_str());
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

void storage_set_custom_profile(const CustomProfile* profile) {
    JsonDocument doc;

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
    prefs.putString("profile", json);

    Serial.printf("[Storage] Custom profile saved: %d points, mode=%d\n",
                  profile->pointCount, profile->mode);
}

void storage_get_custom_profile(CustomProfile* profile) {
    // Set defaults
    profile->enabled = false;
    profile->mode = PROFILE_MODE_HOUR;
    profile->pointCount = 0;
    profile->bedtimeHour = 22;
    profile->bedtimeMinute = 0;
    profile->wakeHour = 7;
    profile->wakeMinute = 0;

    String json = prefs.getString("profile", "");
    if (json.length() == 0) return;

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, json);
    if (err) {
        Serial.printf("[Storage] Profile parse error: %s\n", err.c_str());
        return;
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

void storage_factory_reset(void) {
    prefs.clear();
    Serial.println("[Storage] Factory reset complete");
}
