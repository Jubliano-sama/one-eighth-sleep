#include "temperature.h"
#include "temp_safety.h"
#include "esp_partition.h"
#include "sys_log.h"
#include "ff_scan.h"
#include <thread>
#include "DallasTemperature.h"
#include "actuators.h"
#include "custom_profile.h"
#include "history_stream.h"
#include "pid.h"
#include "sleep_session.h"
#include "thermal_alarm.h"
#include "SPIFFS.h"
#include <ArduinoJson.h>
#include <cassert>
#include <fstream>

static constexpr time_t bedtime = 1704146400; // 22:00 UTC
static time_t wall;
static uint32_t ticks = 1000;
uint32_t millis() {
    return ticks;
}
extern "C" time_t time(time_t* out) noexcept {
    if (out)
        *out = wall;
    return wall;
}
static unsigned faultLogs;
void sys_log(uint8_t level, const char*, ...) { if (level >= LOG_WARN) ++faultLogs; }
void sys_log_event(const char*, ...) {}
struct AsyncWebServerRequest {
    int code = 0;
    void send(int status, const char* = nullptr, const char* = nullptr) { code = status; }
};
#include "settings_handlers.inc"
static int post(void (*handler)(AsyncWebServerRequest*, JsonVariantConst), const char* json) {
    JsonDocument doc;
    assert(!deserializeJson(doc, json));
    AsyncWebServerRequest request;
    handler(&request, doc.as<JsonVariantConst>());
    return request.code;
}
static void advance(uint32_t seconds) {
    ticks += seconds * 1000;
    wall += seconds;
}

static void boot(time_t clock) {
    wall = clock;
    storage_init();
    pid_init(nullptr);
    actuators_init();
    temp_history_init();
    thermal_alarm_init();
    custom_profile_init();
    sleep_session_init();
}

static SleepSettings settings(bool custom, bool preWarm) {
    return {21.5, 26, 15, 2, 7, 15, custom, preWarm, true};
}

static void seed_profile() {
    CustomProfile p{};
    strcpy(p.name, "Late shift");
    p.mode = PROFILE_MODE_ELAPSED;
    p.bedtimeHour = 22;
    p.wakeHour = 8;
    p.points[0] = {0, 19};
    p.points[1] = {240, 23};
    p.pointCount = 2;
    assert(custom_profile_set(&p, 2));
}

static void check_template() {
    CustomProfile p{};
    custom_profile_get(&p, 2);
    assert(!strcmp(p.name, "Late shift") && !p.enabled && p.wakeHour == 8);
    assert(p.pointCount == 2 && p.points[0].targetTemp == 19 && p.points[1].targetTemp == 23);
}

static void drain(HistoryStream& stream, size_t capacity, std::string& out) {
    uint8_t block[128];
    size_t n;
    while ((n = stream.read(block, capacity)) != 0)
        out.append((const char*)block, n);
}

static void check_downloads() {
    SessionReader saved;
    assert(session_open(0, saved) && saved.header.entryCount == 3);
    HistoryStream night(saved), live;
    std::string nightJson, liveJson;
    uint8_t byte;
    assert(night.read(&byte, 1) == 1);
    nightJson += char(byte);
    drain(live, 2, liveJson);
    drain(night, 1, nightJson);
    JsonDocument a, b;
    assert(!deserializeJson(a, nightJson) && !deserializeJson(b, liveJson));
    auto rows = a["data"];
    assert(rows.size() == 3 && rows[0]["s"] == 0 && rows[1]["s"] == 1800 && rows[2]["s"] == 9000);
    assert(rows[1]["t"] == 20 && rows[1]["p"] == -100 && rows[1]["o"] == 1 && rows[1]["a"] == 18);
    assert(rows[2]["t"].isNull() && rows[2]["g"] == 21);
    assert(b["data"].size() == 1 && b["data"][0]["t"].isNull());
}

int main(int argc, char** argv) {
    assert(argc == 2);
    std::string op = argv[1];
    if (op == "inhibit") {
        boot(bedtime);
        assert(sleep_start(settings(false, false), false));
        sleep_control_tick(10);
        assert(!hostPwm[PWM_CH_RPWM] && hostGpio[PIN_COOLING_SYSTEM] == HIGH);
        for (int i = 0; i < 80; ++i) hostInterrupt[PIN_PUMP_TACH]();
        advance(1);
        actuators_update_tach();
        sleep_control_tick(10);
        assert(hostPwm[PWM_CH_RPWM] == 255);
        assert(hostGpioOrder[PIN_COOLING_SYSTEM] < hostGpioOrder[PIN_PELTIER_R_EN]);
        assert(hostGpioOrder[PIN_PELTIER_R_EN] < hostPwmOrder[PWM_CH_RPWM]);
        advance(4);
        sleep_control_tick(10);
        assert(!hostPwm[PWM_CH_RPWM] && hostGpio[PIN_COOLING_SYSTEM] == HIGH);
        actuators_emergency_stop();
        for (int power : {-200, 200}) {
            actuators_enable(true);
            pump_set(true);
            peltier_set_power(power);
            auto state = actuators_get_state();
            assert(!state.enabled && !state.pumpOn && !state.peltierDuty);
            assert(!hostPwm[PWM_CH_RPWM] && !hostPwm[PWM_CH_LPWM]);
        }
        actuators_clear_temp_inhibit();
        pump_safety_set_bypass(true);
        sleep_control_tick(40);
        assert(hostPwm[PWM_CH_LPWM] == 255);
        assert(sleep_stop());
        assert(hostGpio[PIN_PELTIER_R_EN] == LOW && hostGpio[PIN_PELTIER_L_EN] == LOW);
    } else if (op == "alarm") {
        boot(bedtime);
        ThermalAlarmConfig alarm{true, 23, 55, 28, 15, 30};
        assert(sleep_set_alarm(alarm));
        thermal_alarm_set_pin_config(true, 5, 0);
        wall = bedtime + 115 * 60;
        thermal_alarm_loop();
        assert(!thermal_alarm_is_active() && !hostGpio[PIN_ALARM_OUT]);
        auto setup = settings(false, false);
        setup.wakeHour = 23; setup.wakeMinute = 55;
        assert(sleep_start(setup, false));
        assert(thermal_alarm_is_active() && hostGpio[PIN_ALARM_OUT] == HIGH);
        advance(4);
        thermal_alarm_loop();
        assert(hostGpio[PIN_ALARM_OUT] == HIGH);
        advance(1);
        thermal_alarm_tick_pin();
        assert(hostGpio[PIN_ALARM_OUT] == LOW);
        thermal_alarm_snooze();
        advance(10 * 60);
        thermal_alarm_loop();
        assert(!thermal_alarm_is_active() && !thermal_alarm_is_pin_active());
        advance(20 * 60);
        thermal_alarm_loop();
        assert(thermal_alarm_should_shutoff());
        sleep_session_tick();
        assert(sleep_mode() == MODE_OFF);
    } else if (op == "alarmshift") {
        boot(bedtime);
        constexpr auto later = R"({"deltaMinutes":15})";
        constexpr auto earlier = R"({"deltaMinutes":-15})";
        assert(post(handleShiftAlarm, R"({"deltaMinutes":30})") == 400);
        assert(post(handleShiftAlarm, later) == 409);
        auto setup = settings(false, false);
        setup.alarmEnabled = false;
        assert(sleep_start(setup, false));
        assert(post(handleShiftAlarm, later) == 409);
        assert(sleep_stop());

        CustomProfile profile{};
        strcpy(profile.name, "Overnight");
        profile.mode = PROFILE_MODE_PERCENT;
        profile.bedtimeHour = 22;
        profile.wakeHour = 8;
        profile.points[0] = {0, 19};
        profile.points[1] = {100, 25};
        profile.pointCount = 2;
        assert(custom_profile_set(&profile, 2));
        assert(thermal_alarm_set_pin_config(true, 5, 0));
        setup = settings(true, false);
        setup.wakeHour = 23; setup.wakeMinute = 55;
        assert(sleep_start(setup, true));
        advance(40 * 60);
        assert(post(handleShiftAlarm, later) == 200);
        auto defaults = sleep_defaults();
        assert(defaults.wakeHour == 0 && defaults.wakeMinute == 10);
        assert(custom_profile_get_elapsed_minutes() == 40);
        assert(fabs(custom_profile_get_progress() - 40.0f / 130) < 0.001f);
        assert(post(handleShiftAlarm, earlier) == 200);
        assert(fabs(custom_profile_get_progress() - 40.0f / 115) < 0.001f);
        assert(post(handleShiftAlarm, later) == 200);

        std::ofstream("deny-writes").close();
        assert(post(handleShiftAlarm, earlier) == 503);
        std::filesystem::remove("deny-writes");
        ThermalAlarmConfig alarm;
        thermal_alarm_get(&alarm);
        assert(alarm.hour == 0 && alarm.minute == 10 && alarm.targetTemp == 26 && alarm.rampMinutes == 15);
        SleepCheckpoint n;
        assert(storage_load_night(n) && n.startedAt == bedtime && n.profileAt == bedtime && n.occupied &&
               n.wakeEpoch == bedtime + 130 * 60);
    } else if (op == "alarmshiftresume") {
        boot(bedtime + 100 * 60);
        sleep_session_tick();
        assert(sleep_mode() == MODE_ON && !thermal_alarm_is_active());
        advance(15 * 60);
        thermal_alarm_loop();
        assert(thermal_alarm_is_active() && !hostGpio[PIN_ALARM_OUT]);
        advance(5 * 60);
        assert(post(handleShiftAlarm, R"({"deltaMinutes":-15})") == 409);
        advance(10 * 60);
        thermal_alarm_loop();
        assert(hostGpio[PIN_ALARM_OUT] == HIGH);
        advance(30 * 60);
        thermal_alarm_loop();
        sleep_session_tick();
        assert(sleep_mode() == MODE_OFF);
    } else if (op == "dst") {
        boot(0);
        assert(scheduler_set_timezone("CET-1CEST,M3.5.0,M10.5.0/3"));
        tm utc{};
        utc.tm_year = 126; utc.tm_mon = 2; utc.tm_mday = 29;
        // 00:45 UTC is 01:45 CET. The clock skips from 01:59 to 03:00.
        wall = timegm(&utc) + 45 * 60;
        auto setup = settings(false, false);
        setup.wakeHour = 2; setup.wakeMinute = 30;
        assert(sleep_start(setup, false));
        SleepCheckpoint n;
        assert(storage_load_night(n) && n.wakeEpoch == wall + 15 * 60);
        assert(thermal_alarm_is_active());
        assert(sleep_shift_alarm(true) == AlarmShiftResult::Shifted);
        assert(storage_load_night(n) && n.wakeEpoch == wall + 30 * 60 &&
               n.settings.wakeHour == 3 && n.settings.wakeMinute == 15);
        assert(!thermal_alarm_is_active());
        assert(sleep_shift_alarm(false) == AlarmShiftResult::Shifted);
        assert(storage_load_night(n) && n.wakeEpoch == wall + 15 * 60 &&
               n.settings.wakeHour == 3 && n.settings.wakeMinute == 0);
        // Both repeated 02:50 wall times resolve to the earlier occurrence for this night.
        tm fall{}; fall.tm_year = 126; fall.tm_mon = 9; fall.tm_mday = 25;
        time_t fallMidnight = timegm(&fall);
        assert(scheduler_wake_epoch(fallMidnight-3600, 2, 50, 30) == fallMidnight + 50*60);
        advance(45 * 60);
        thermal_alarm_loop(); sleep_session_tick();
        assert(sleep_mode() == MODE_OFF);
    } else if (op == "poststart" || op == "postresume") {
        bool starting = op == "poststart";
        boot(bedtime + (starting ? 125 : 150) * 60);
        if (starting) {
            auto setup = settings(false, false);
            setup.wakeHour = 23; setup.wakeMinute = 55;
            assert(sleep_start(setup, false));
            SleepCheckpoint n;
            assert(storage_load_night(n) && n.wakeEpoch == bedtime + 115 * 60);
        } else {
            assert(sleep_waiting_for_clock());
            sleep_session_tick();
            assert(sleep_mode() == MODE_OFF);
        }
    } else if (op == "probes") {
        boot(bedtime);
        storage_set_sensor_role(SENSOR_ROLE_AMBIENT, hostProbes[1].rom);
        assert(temperature_init());
        temperature_read_all();
        assert(temperature_get_cached() == 21.2f && temperature_get_ambient() == 19.1f);
        advance(6);
        assert(isnan(temperature_get_cached()));
        temperature_read_all();
        assert(isfinite(temperature_get_cached()));
        unsigned before = faultLogs;
        hostProbes[0].present = false;
        for (int i = 0; i < 180; ++i) {
            advance(1); temperature_read_all();
            assert(isnan(temperature_get_cached()));
        }
        assert(faultLogs == before + 1);
        uint8_t addr[8]{};
        assert(storage_get_sensor_role(SENSOR_ROLE_PRIMARY, addr) && !memcmp(addr, hostProbes[0].rom, 8));
        hostProbes[0].present = true;
        for (int i = 0; i < 10; ++i) { advance(1); temperature_read_all(); }
        assert(temperature_get_cached() == 21.2f && faultLogs == before + 2);
    } else if (op == "snapshots") {
        boot(bedtime);
        temp_history_add(21, 22, 0, 0, 0, 18);
        ambient_history_add(18); ambient_history_add(NAN);
        temp_history_save();
        auto snapshot = [](const char* path) {
            std::ifstream f(path, std::ios::binary);
            return std::string(std::istreambuf_iterator<char>(f), {});
        };
        auto old = snapshot("flash/temp_history.bin"), amb = snapshot("flash/ambient_history.bin");
        assert(old.size() == 8 + sizeof(TempHistoryCompact) && amb.size() == 8 + 2*sizeof(float));
        temp_history_add(25, 22, 0, 0, 0, NAN);
        hostFlashWriteBudget = 10;
        temp_history_save();
        assert(snapshot("flash/temp_history.bin") == old && snapshot("flash/ambient_history.bin") == amb);
        hostFlashWriteBudget = SIZE_MAX;
        std::filesystem::rename("flash/temp_history.bin", "flash/temp_history.bin.bak");
        std::ofstream("flash/temp_history.bin.tmp") << "torn";
        assert(temp_history_init() && temp_history_get_count() == 1 && ambient_history_get_count() == 2);
        float ambient = 0;
        assert(ambient_history_get_entry(1, &ambient) && isnan(ambient));
        assert(snapshot("flash/temp_history.bin") == old);
        hostFlashCapacity = SPIFFS.usedBytes() + 2;
        uint8_t bytes[4]{};
        auto f = SPIFFS.open("/cap", "w");
        assert(f.write(bytes, 4) == 2 && f.write(bytes, 1) == 0);
    } else if (op == "legacy_partition") {
        hostFirstProgrammedByte = 0x3D0000 - 0x310000;
        SPIFFS.mountFails = true;
        std::ofstream("flash/old-session") << "existing data";
        assert(!temp_history_init() && strstr(temp_history_mount_error(), "0x3D0000"));
        assert(SPIFFS.exists("/old-session"));
        SPIFFS.allowFormat = true;
        assert(temp_history_reinitialize() && !temp_history_mount_failed() && !SPIFFS.exists("/old-session"));
        assert(!temp_history_reinitialize());
    } else if (op == "api") {
        boot(bedtime);
        assert(post(handleSetSettings, R"({"pid":{"kp":40,"ki":3,"kd":78},"control":{"ffHeat":2,"ffCool":4},"alarm":{"preMinutes":19,"pinDuration":5,"pinEnabled":true}})") == 200);
        assert(post(handleSetSettings, R"({"pid":{"ki":1},"control":{"ffCool":3},"alarm":{"shutoffMinutes":8,"pinEnabled":false}})") == 200);
        float kp, ki, kd; storage_get_pid_gains(&kp,&ki,&kd);
        assert(kp == 40 && ki == 1 && kd == 78);
        float heat, cool; storage_get_feedforward(&heat, &cool);
        assert(heat == 2*2.55f && cool == 3*2.55f);
        ThermalAlarmConfig alarm; thermal_alarm_get(&alarm);
        assert(alarm.rampMinutes == 19 && alarm.shutoffMinutes == 8);
        bool enabled; uint16_t duration; storage_get_alarm_pin(&enabled,&duration);
        assert(!enabled && duration == 5);
        for (auto json : {R"({"pid":{"kp":-1}})",R"({"control":{"ambient":null}})",
                          R"({"safetyTempLimits":{"max":56}})",R"({"alarm":{"preMinutes":1440}})"})
            assert(post(handleSetSettings, json) == 400);
        assert(post(handleSetProfile, R"({"mode":1})") == 400);
        assert(post(handleSetProfile, R"({"points":[{"time":0,"temp":99}]})") == 400);
        auto setup = settings(true, false); setup.profileIndex = 0;
        assert(sleep_start(setup, false));
        assert(post(handleSetProfile, R"({"index":0,"clearPoints":true,"points":[]})") == 409);
        assert(post(handleSetProfile, R"({"index":1,"setActive":true})") == 409);
        assert(post(handleSetAlarm, R"({"hour":8,"minute":15,"target":25,"preMinutes":8,"shutoffMinutes":22})") == 200);
        SleepCheckpoint n;
        assert(storage_load_night(n) && n.settings.wakeHour == 8 && n.settings.wakeMinute == 15 &&
               n.settings.alarmTarget == 25 && n.settings.preMinutes == 8 && n.shutoffMinutes == 22 &&
               n.wakeEpoch == bedtime + 10*3600 + 15*60);
        std::ofstream("deny-writes").close();
        assert(post(handleSetSettings, R"({"pid":{"kp":2}})") == 503);
        pid_get_gains(&kp,&ki,&kd); assert(kp == 40);
    } else if (op == "scan") {
        boot(bedtime);
        storage_set_sensor_role(SENSOR_ROLE_AMBIENT, hostProbes[1].rom);
        assert(temperature_init());
        hostProbes[0].celsius = 20;
        temperature_read_all();
        pump_safety_set_bypass(true);
        ff_scan_init();
        bool starts[2];
        std::thread a([&]{ starts[0] = ff_scan_start(20,21,1,1,1); });
        std::thread b([&]{ starts[1] = ff_scan_start(20,21,1,1,1); });
        a.join(); b.join();
        assert(starts[0] != starts[1]);
        ThermalAlarmConfig cfg{true,22,0,35,20,30};
        assert(sleep_set_alarm(cfg));
        static bool skipped;
        hostOnDelay = [](uint32_t ms) {
            advance(ms/1000); thermal_alarm_loop(); sleep_session_tick();
            sleep_control_tick(20);
            hostProbes[0].celsius = pid_get_setpoint();
            assert(sleep_mode() == MODE_ON && hostProbes[0].celsius <= 21);
            temperature_read_all();
            FFScanStatus status; FFScanPoint pts[FF_SCAN_MAX_POINTS];
            ff_scan_snapshot(&status, pts, FF_SCAN_MAX_POINTS);
            if (!skipped && !strcmp(status.phase, "measuring")) {
                actuators_enable(false); skipped = true;
            }
        };
        hostTaskEntry(nullptr);
        FFScanStatus status; FFScanPoint pts[FF_SCAN_MAX_POINTS];
        assert(ff_scan_snapshot(&status, pts, FF_SCAN_MAX_POINTS) == 2 && status.done && !status.running);
        assert(skipped && pts[0].samples == 29 && pts[1].samples == 30);
        assert(sleep_mode() == MODE_OFF && !actuators_get_state().enabled && storage_load_ff_curve().length());
        assert(ff_scan_start(20,21,1,1,1));
        hostOnDelay = [](uint32_t){ assert(sleep_stop() && !sleep_start(settings(false,false), false)); };
        hostTaskEntry(nullptr);
        assert(sleep_start(settings(false,false), false));
    } else if (op == "weekly") {
        boot(bedtime);
        ScheduleEntry e{true, 127, 22, 0, 28, TRANSITION_INSTANT, 0};
        assert(scheduler_replace_all(&e, 1));
        pid_set_setpoint(19); scheduler_loop(); assert(pid_get_base_setpoint() == 19);
        e.minute = 1; e.transition = TRANSITION_RAMP; e.rampMinutes = 2;
        assert(scheduler_replace_all(&e, 1));
        assert(sleep_start(settings(false, false), false));
        advance(60); scheduler_loop(); sleep_control_tick(21);
        assert(pid_get_base_setpoint() == 21.5f);
        advance(60); sleep_control_tick(21);
        assert(pid_get_base_setpoint() == 24.75f);
        pid_set_setpoint(20); sleep_note_activity(20);
        advance(60); scheduler_loop(); sleep_control_tick(21);
        assert(pid_get_base_setpoint() == 20);
    } else if (op == "bounds") {
        boot(bedtime);
        for (float v : {-1.f, INFINITY, NAN, 10001.f}) {
            pid_set_gains(1, 2, 3); pid_set_gains(v, 20, 30);
            float kp, ki, kd; pid_get_gains(&kp, &ki, &kd);
            assert(kp == 1 && ki == 2 && kd == 3);
            std::ofstream("nvs/pid_kp", std::ios::binary).write((char*)&v, sizeof(v));
            storage_get_pid_gains(&kp, nullptr, nullptr);
            assert(kp == PID_KP);
        }
        assert(!temp_safety_set_limits(-1, 45) && !temp_safety_set_limits(5, 56));
        assert(!temp_safety_set_limits(NAN, 45) && !temp_safety_set_limits(0, INFINITY));
        assert(storage_set_safety_temp_limits(-100, 100));
        float lo, hi; storage_get_safety_temp_limits(&lo, &hi);
        assert(lo == TEMP_SAFE_MIN && hi == TEMP_SAFE_MAX);
        assert(storage_set_safety_temp_limits(10, 30) && storage_set_temp_limits(0, 55));
        storage_get_temp_limits(&lo, &hi);
        assert(lo == 10 && hi == 30);
        pid_set_setpoint(22); pid_apply_target(NAN); pid_set_setpoint(INFINITY);
        assert(pid_get_setpoint() == 22 && pid_get_base_setpoint() == 22);
        pid_enable(true); assert(pid_compute(NAN) == 0);
    } else if (op == "stopretry") {
        boot(bedtime);
        assert(sleep_start(settings(false, false), false));
        std::ofstream("deny-writes").close();
        assert(!sleep_stop() && sleep_mode() == MODE_OFF);
        SleepCheckpoint n;
        assert(storage_get_mode() == MODE_ON && storage_load_night(n) && n.running);
        std::filesystem::remove("deny-writes");
        sleep_session_tick();
        assert(storage_get_mode() == MODE_OFF && storage_load_night(n) && !n.running);
    } else if (op == "startfail" || op == "startfailboot") {
        boot(bedtime);
        if (op == "startfail") {
            std::ofstream("deny-mode").close();
            assert(!sleep_start(settings(false, false), false));
            SleepCheckpoint n;
            assert(storage_load_night(n) && n.running && storage_get_mode() == MODE_OFF);
            std::filesystem::remove("deny-mode");
        } else {
            sleep_session_tick();
            assert(!sleep_waiting_for_clock() && sleep_mode() == MODE_OFF);
        }
    } else if (op == "rotation") {
        boot(0);
        const TempHistoryCompact row{};
        for (int i = 0; i < SESSION_SLOT_COUNT * 3; ++i) {
            recording_start(0);
            recording_sample(row);
            assert(recording_finish());
            SessionReader r;
            assert(session_open(i % SESSION_SLOT_COUNT, r) && r.sequence == unsigned(i+1));
        }
        SessionReader r;
        assert(session_open(0, r) && !session_delete(0));
        recording_start(0); recording_sample(row);
        assert(recording_finish());
        SessionReader next;
        assert(session_open(1, next) && next.sequence == 16);
        r = {}; assert(session_delete(0));
    } else if (op == "profilecheck") {
        boot(bedtime);
        CustomProfile p;
        custom_profile_get(&p, 0);
        p.mode = PROFILE_MODE_PERCENT;
        assert(!custom_profile_points_valid(p) && !custom_profile_set(&p, 0));
        p.pointCount = 2; p.points[0] = {0, 20}; p.points[1] = {100, 30};
        assert(custom_profile_set(&p, 0));
        custom_profile_start_session(true, false, 7*60, 270*60000UL, 0);
        assert(custom_profile_get_target() == 25);
        p.points[1].targetTemp = 26; assert(custom_profile_set(&p, 0));
        assert(custom_profile_get_target() == 23);
        p.pointCount = 0; assert(!custom_profile_set(&p, 0));
    } else if (op == "pid") {
        boot(bedtime);
        pid_set_gains(0, 0, 100);
        pid_set_setpoint(22);
        pid_enable(true);
        advance(1);
        assert(pid_compute(22) == 0);
        pid_set_ambient(10, true);
        advance(900);
        pid_set_ambient(30);
        float first = pid_get_ambient_ema();
        advance(900);
        pid_set_ambient(30);
        assert(first > 10 && pid_get_ambient_ema() > first && pid_get_ambient_ema() < 30);
        pid_set_ambient(17, true);
        assert(pid_get_ambient_ema() == 17);
    } else if (op == "ring") {
        boot(bedtime);
        for (int i = 0; i < TEMP_HISTORY_SIZE; ++i)
            temp_history_add(i % 100, 21, 0, 0, 0, NAN);
        for (int i = 0; i < AMBIENT_HISTORY_SIZE; ++i) ambient_history_add(i % 100);
        HistoryStream stream;
        temp_history_add(99, 21, 0, 0, 0, NAN);
        ambient_history_add(99);
        std::string json;
        drain(stream, 7, json);
        JsonDocument doc;
        assert(!deserializeJson(doc, json));
        assert(doc["data"].size() == TEMP_HISTORY_SIZE - 1);
        for (int i = 1; i < TEMP_HISTORY_SIZE; ++i) assert(doc["data"][i-1]["t"] == i % 100);
        assert(doc["ambient"][0].isNull() && doc["ambient"][1] == 1);
    } else if (op == "clockfix") {
        boot(0);
        assert(sleep_start(settings(false, false), false));
        assert(sleep_shift_alarm(false) == AlarmShiftResult::Shifted);
        advance(120);
        wall = bedtime + 120;
        sleep_session_tick();
    } else if (op == "clockresume") {
        boot(bedtime + 180);
        sleep_session_tick();
        assert(sleep_mode() == MODE_ON);
        SleepCheckpoint n;
        assert(storage_load_night(n) && n.settings.wakeHour == 7 && n.settings.wakeMinute == 0 &&
               n.wakeEpoch == bedtime + 9 * 3600);
        temp_history_add(22, 21, 0, 0, 0, NAN);
        assert(sleep_stop());
        SessionReader r;
        assert(session_open(0, r) && r.header.startEpoch == bedtime && r.header.entryCount == 2);
        assert(!session_open(1, r));
    } else if (op == "backup") {
        boot(bedtime);
        assert(sleep_start(settings(false, false), false) && sleep_stop());
        const char* bin = "flash/session_0.bin";
        const char* bak = "flash/session_0.bin.bak";
        std::filesystem::copy_file(bin, bak);
        recording_init(true);
        assert(!std::filesystem::exists(bak));
        std::filesystem::copy_file(bin, bak);
        SessionHeader header{0x534C4550, uint32_t(bedtime), 1, 30000, 1};
        TempHistoryCompact row = temp_history_pack({21, 21, NAN, 0, 0, 0});
        std::ofstream(bin, std::ios::trunc | std::ios::binary).write(reinterpret_cast<char*>(&header), sizeof(header));
        std::ofstream backup(bak, std::ios::trunc | std::ios::binary);
        backup.write(reinterpret_cast<char*>(&header), sizeof(header));
        backup.write(reinterpret_cast<char*>(&row), sizeof(row));
        backup.close();
        SessionReader r;
        r.partial = true;
        assert(session_open(0, r) && !r.partial && r.header.entryCount == 1);
        r = {};
        recording_init(true);
        assert(!std::filesystem::exists(bak) && session_open(0, r) && r.header.entryCount == 1);
    } else if (op == "start") {
        boot(bedtime);
        seed_profile();
        assert(sleep_start(settings(true, true), false));
        assert(custom_profile_is_prewarming());
        assert(custom_profile_get_target() == 19);
        assert(sleep_set_warm(true));
        assert(sleep_warm_seconds() == 1800);
        check_template();
    } else if (op == "early") {
        boot(bedtime + 300);
        sleep_session_tick();
        assert(sleep_mode() == MODE_ON && sleep_warm_seconds() == 1500);
        sleep_control_tick(21.5f);
        assert(pid_get_setpoint() == 19.5f && custom_profile_is_prewarming());
        assert(sleep_set_warm(false));
    } else if (op == "inbed") {
        boot(0);
        sleep_session_tick();
        assert(sleep_waiting_for_clock() && sleep_mode() == MODE_OFF);
        wall = bedtime + 1800;
        sleep_session_tick();
        assert(sleep_mode() == MODE_ON && custom_profile_is_prewarming());
        assert(sleep_warm_seconds() == 0);
        assert(sleep_set_occupied(true, true));
        temp_history_add(20, 19, 255, 2, 1, 18);
        check_template();
    } else if (op == "resume") {
        boot(bedtime + 9000);
        sleep_session_tick();
        assert(sleep_mode() == MODE_ON && pid_get_occupied());
        assert(!custom_profile_is_prewarming() && custom_profile_get_progress() == 0.5f);
        sleep_control_tick(21.5f);
        assert(pid_get_setpoint() == 21);
        temp_history_add(NAN, 21, 0, 0, 1, NAN);
        SPIFFS.failRename = true;
        assert(!sleep_stop() && sleep_mode() == MODE_OFF);
        SPIFFS.failRename = false;
        assert(sleep_stop());
        check_downloads();
        check_template();
    } else if (op == "off") {
        boot(bedtime + 9500);
        sleep_session_tick();
        assert(sleep_mode() == MODE_OFF);
        auto s = sleep_defaults();
        assert(s.custom && s.preWarm && s.profileIndex == 2 && s.wakeMinute == 15 && s.preMinutes == 15);
        check_template();
    } else if (op == "expired" || op == "afterwake" || op == "backward") {
        wall = op == "expired"     ? bedtime + 13 * 3600
               : op == "afterwake" ? bedtime + 10 * 3600
                                   : bedtime - 10;
        boot(wall);
        sleep_session_tick();
        assert(!sleep_waiting_for_clock() && sleep_mode() == MODE_OFF);
        SessionReader r;
        assert(session_open(0, r) && r.header.entryCount == 1);
    } else if (op == "steady") {
        boot(bedtime);
        seed_profile();
        ticks = UINT32_MAX - 10000;
        assert(sleep_start(settings(false, false), false));
        assert(sleep_set_warm(true));
        sleep_control_tick(21.5f);
        sleep_control_tick(21.5f);
        assert(pid_get_setpoint() == 22 && pid_get_base_setpoint() == 21.5f);
        advance(60);
        assert(sleep_set_warm(true) && sleep_warm_seconds() == 1800);
        sleep_control_tick(21.5f);
        assert(pid_get_setpoint() == 22.5f);
        assert(sleep_adjust_warm(-1) && sleep_warm_offset() == 0.5f);
        pid_set_temp_limits(5, 21.7);
        sleep_control_tick(21.5f);
        assert(fabs(pid_get_setpoint() - 21.7) < 0.001);
        advance(1800);
        sleep_control_tick(21.5f);
        assert(sleep_warm_seconds() == 0 && pid_get_setpoint() == 21.5f);
        pid_set_temp_limits(5, 40);
        assert(sleep_set_warm(true) && sleep_set_warm(false) && !sleep_warm_seconds());
        assert(sleep_set_warm(true));
        wall = bedtime + 9 * 3600 + 14 * 60;
        thermal_alarm_loop();
        sleep_control_tick(21.5f);
        assert(thermal_alarm_is_active() && pid_get_setpoint() == 26);
        assert(!sleep_set_warm(true) && !sleep_adjust_warm(-1));
        assert(sleep_set_warm(false) && pid_get_setpoint() == 26);
        assert(sleep_stop() && !sleep_warm_seconds());
        check_template();
        SessionReader r;
        assert(session_open(0, r) && r.header.entryCount == 1);
    } else if (op == "switch") {
        boot(0);
        seed_profile();
        CustomProfile percent;
        custom_profile_get(&percent, 2);
        percent.mode = PROFILE_MODE_PERCENT;
        percent.points[1] = {100, 25};
        assert(custom_profile_set(&percent, 1));
        ticks = UINT32_MAX - 10000;
        assert(sleep_start(settings(true, true), false));
        assert(sleep_set_profile(true, 1) && custom_profile_is_prewarming());
        assert(!sleep_shift_profile_minutes(15));
        assert(sleep_set_profile(false, 0, 23) && pid_get_setpoint() == 23);
        assert(custom_profile_get_elapsed_minutes() == -1);
        assert(!sleep_set_profile(true, MAX_PROFILES));
        assert(sleep_set_profile(true, 2));
        assert(sleep_shift_profile_minutes(15) && pid_get_setpoint() == 19.25f);
        assert(sleep_adjust_warm(-2) && pid_get_setpoint() == 18.25f);
        wall = bedtime;
        sleep_session_tick();
        advance(15);
        assert(sleep_set_profile(true, 1));
        assert(custom_profile_get_elapsed_minutes() == 15);
        assert(fabs(pid_get_setpoint() - (18 + 6.0f * 15 / 555)) < 0.001f);
        std::ofstream("deny-writes").close();
        assert(!sleep_set_profile(false, 0) && !sleep_shift_profile_minutes(15));
        assert(!sleep_adjust_warm(1) && sleep_warm_offset() == -1);
        assert(custom_profile_get_active() == 1 && custom_profile_get_elapsed_minutes() == 15);
        std::filesystem::remove("deny-writes");
    } else if (op == "shiftresume") {
        boot(bedtime + 60);
        pump_safety_set_bypass(true);
        sleep_session_tick();
        assert(sleep_mode() == MODE_ON && custom_profile_get_active() == 1);
        assert(custom_profile_get_elapsed_minutes() == 16 && sleep_warm_offset() == -1);
        assert(sleep_warm_seconds() == 1740);
        assert(sleep_shift_profile_minutes(-15) && custom_profile_get_elapsed_minutes() == 1);
        assert(sleep_shift_profile_minutes(-15) && custom_profile_get_elapsed_minutes() == 0);
        advance(60);
        assert(custom_profile_get_elapsed_minutes() == 1);
        assert(sleep_shift_profile_minutes(1440) && custom_profile_get_elapsed_minutes() == 1440);
        assert(sleep_adjust_warm(2) && !sleep_warm_seconds());
        assert(sleep_adjust_warm(-20) && sleep_adjust_warm(-1) && sleep_warm_offset() == -10);
        // Verify PID integral survives live profile switches, shifts, and temp adjustments.
        assert(sleep_adjust_warm(0));
        assert(sleep_set_profile(true, 2));
        float targetBefore = pid_get_setpoint();
        sleep_control_tick(targetBefore - 1.0f);
        advance(5);
        sleep_control_tick(targetBefore - 1.0f);
        float ff, pTerm, iBefore, dTerm;
        bool bb = true;
        pid_get_terms(&ff, &pTerm, &iBefore, &dTerm, &bb);
        assert(!bb && iBefore > 0.1f);
        assert(sleep_shift_profile_minutes(15));
        assert(sleep_adjust_warm(1));
        sleep_set_scan_active(false);
        assert(sleep_warm_offset() == 0.5f);
        assert(sleep_set_profile(true, 1));
        float adoptedTarget = custom_profile_get_target();
        assert(sleep_set_profile(false, 0));
        assert(fabs(pid_get_base_setpoint() - adoptedTarget) < 0.001f);
        advance(1);
        sleep_control_tick(pid_get_setpoint());
        float iAfter = 0;
        pid_get_terms(&ff, &pTerm, &iAfter, &dTerm, &bb);
        assert(!bb && fabs(iAfter - iBefore) < 0.01f);
        assert(sleep_stop());
        SessionReader r;
        assert(session_open(0, r) && r.header.entryCount == 1);
    } else if (op == "migration") {
        boot(bedtime);
        struct OldNight {
            uint32_t version;
            SleepSettings settings;
            uint32_t startedAt, profileAt, activityAt, warmUntil;
            bool running, preWarming, occupied;
        } old{1, settings(false, false), bedtime, bedtime, bedtime, bedtime + 1800, true, false, true};
        std::ofstream("nvs/night_v1", std::ios::binary).write((const char*)&old, sizeof(old));
        SleepCheckpoint n;
        assert(storage_load_night(n) && n.version == 2 && n.profileOffsetSec == 0);
        assert(n.warmSteps == 1 && n.warmUntil == bedtime + 1800 && n.occupied);
        n.warmSteps = -3;
        assert(storage_save_night(n) && storage_load_night(n) && n.warmSteps == -3);
        std::filesystem::resize_file("nvs/night_v2", offsetof(SleepCheckpoint, wakeEpoch));
        assert(storage_load_night(n) && n.shutoffMinutes == UINT32_MAX && !n.wakeEpoch && n.warmSteps == -3);
        n.profileOffsetSec = 86401;
        assert(storage_save_night(n) && !storage_load_night(n));
        n.profileOffsetSec = 0;
        n.warmSteps = 21;
        assert(storage_save_night(n) && !storage_load_night(n));
    } else if (op == "offline") {
        boot(0);
        assert(sleep_start(settings(false, false), false));
    } else if (op == "cannotresume") {
        boot(bedtime + 120);
        assert(!sleep_waiting_for_clock() && sleep_mode() == MODE_OFF);
        SessionReader r;
        assert(session_open(0, r) && r.header.entryCount == 1 && r.header.startEpoch == 0);
    } else if (op == "storage") {
        boot(bedtime);
        seed_profile();
        CustomProfile p;
        custom_profile_get(&p, 2);
        p.pointCount = 0;
        std::ofstream("deny-writes").close();
        assert(!custom_profile_set(&p, 2));
        check_template();
        assert(!sleep_start(settings(false, false), false));
        assert(sleep_mode() == MODE_OFF);
        std::filesystem::remove("deny-writes");
        // A partial header should not block future nights or delete a completed slot.
        SessionHeader corrupt{0x534C5032, 0, 0, 0, 0};
        std::ofstream("flash/session_3.part", std::ios::binary).write((char*)&corrupt, sizeof(corrupt));
        std::ofstream("flash/session_4.bin.bak") << "bad";
        std::ofstream("flash/session_4.part") << "SL";
        recording_init(true);
        assert(recording_finish());
        assert(!SPIFFS.exists("/session_3.part") && !SPIFFS.exists("/session_4.bin.bak"));
        assert(sleep_start(settings(false, false), false) && sleep_stop());
        SPIFFS.mountFails = true;
        temp_history_init();
        assert(recording_error() && SPIFFS.exists("/session_0.bin"));
    } else if (op == "overnight") {
        boot(bedtime);
        // Simulate an already-full live history ring before starting a new night.
        for (int i = 0; i < TEMP_HISTORY_SIZE + 10; ++i)
            temp_history_add(20, 20, 1, 1, 0, 18);
        assert(sleep_start(settings(false, false), false));
        for (int i = 0; i < 8 * 360; ++i) {
            advance(10);
            temp_history_add(21, 22, 100, 1, 1, 18);
        }
        assert(sleep_stop());
        SessionReader r;
        assert(session_open(0, r) && r.header.entryCount == 961);
        {
        HistoryStream exportNight(r);
        std::string data;
        drain(exportNight, 53, data);
        JsonDocument result;
        assert(!deserializeJson(result, data));
        assert(result["data"].size() == 961 && result["data"][960]["s"] == 28800);
        }
        r = {};
        for (int i = 1; i < SESSION_SLOT_COUNT; ++i) {
            advance(60);
            assert(sleep_start(settings(false, false), false) && sleep_stop());
        }
        advance(60);
        assert(sleep_start(settings(false, false), false));
        SPIFFS.failRename = true;
        assert(!sleep_stop());
        SessionReader previous;
        assert(session_open(0, previous) && previous.header.entryCount == 961);
        previous = {};
        SPIFFS.failRename = false;
        assert(sleep_stop());
        SessionReader newest;
        assert(session_open(0, newest) && newest.header.entryCount == 1);
    } else if (op == "torn") {
        boot(bedtime + 9000);
        sleep_session_tick();
        assert(sleep_mode() == MODE_ON && !recording_error());
        SessionReader interrupted;
        assert(session_open(0, interrupted) && interrupted.partial &&
               interrupted.header.entryCount == 2);
        temp_history_add(22, 21, 0, 0, 1, 20);
    } else if (op == "torn_again") {
        boot(bedtime + 9060);
        sleep_session_tick();
        temp_history_add(23, 21, 0, 0, 1, 20);
        assert(sleep_stop());
        SessionReader resumed;
        assert(session_open(1, resumed) && resumed.header.entryCount == 2 && resumed.durationSeconds == 60);
        assert(!session_open(2, resumed));
    } else if (op == "legacy") {
        boot(bedtime);
        SessionHeader h{0x534C4550, uint32_t(bedtime), 1, 30000, 2};
        TempHistoryCompact row = temp_history_pack({21, 24, NAN, 255, 1, 0});
        File f = SPIFFS.open("/session_4.bin", "w");
        f.write((uint8_t*)&h, sizeof(h));
        f.write((uint8_t*)&row, sizeof(row));
        f.write((uint8_t*)&row, sizeof(row));
        f.close();
        SessionReader r;
        assert(session_open(4, r) && r.durationSeconds == 60);
        HistoryStream stream(r);
        std::string out;
        drain(stream, 3, out);
        JsonDocument doc;
        assert(!deserializeJson(doc, out));
        assert(doc["data"][1]["s"] == 30 && doc["data"][1]["p"] == 100);
        std::filesystem::resize_file("flash/session_4.bin", sizeof(h) + sizeof(row) + 1);
        SessionReader partial;
        assert(session_open(4, partial) && partial.partial && partial.header.entryCount == 1);
    } else
        assert(false);
    puts(argv[1]);
}
