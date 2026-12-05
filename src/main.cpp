#include <Arduino.h>
#include "config.h"
#include "sys_log.h"
#include "crash_log.h"
#include "actuators.h"
#include "temperature.h"
#include "pid.h"
#include "wifi_manager.h"
#include "web_server.h"
#include "scheduler.h"
#include "thermal_alarm.h"
#include "custom_profile.h"
#include "storage.h"
#include "display.h"
#include "temp_history.h"
#include "ff_scan.h"
#include "temp_safety.h"

#include "sleep_session.h"
#include <esp_system.h>
#include <atomic>

// Task handles
static TaskHandle_t tempTaskHandle = NULL;
static TaskHandle_t pidTaskHandle = NULL;
static TaskHandle_t schedulerTaskHandle = NULL;

// Safety flags
static std::atomic<bool> safetyTripped{false};
// Forward declarations
static void historyTask(void*) {
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(TEMP_HISTORY_SAVE_INTERVAL_MS));
        temp_history_save();
    }
}
static void tempTask(void* parameter);
static void pidTask(void* parameter);
static void schedulerTask(void* parameter);
static void checkSafety(float temp);

bool temperature_safety_tripped() { return safetyTripped.load(); }

void setup() {
    actuators_init();
    uint32_t boot = crash_log_begin();
    Serial.begin(115200);
    delay(1000);

    sys_log(LOG_INFO, "DIY Eight Sleep - Temperature Control starting");

    // Initialize storage first (loads saved settings)
    storage_init();

    // Initialize FF scan (load saved curve)
    ff_scan_init();

    // Initialize display
    if (display_init()) {
        display_boot_screen();
    }

    // Initialize temperature history (also mounts SPIFFS)
    bool mounted = temp_history_init();
    sys_log_load_persistent(mounted, boot);
    esp_reset_reason_t reason = esp_reset_reason();
    sys_log((reason >= ESP_RST_PANIC && reason <= ESP_RST_WDT) || reason == ESP_RST_BROWNOUT ? LOG_WARN : LOG_INFO,
            "Boot reset reason: %d", int(reason));

    // Initialize actuators (PWM, GPIO)
    actuators_set_runoff_ms(storage_get_pump_runoff_ms());
    pump_safety_set_bypass(storage_get_pump_safety_bypass());
    peltier_set_swapped(storage_get_peltier_swapped());

    // Initialize temperature sensor
    if (!temperature_init()) {
        sys_log(LOG_WARN, "No temperature sensor found");
    }

    // Initialize PID controller
    float kp, ki, kd;
    storage_get_pid_gains(&kp, &ki, &kd);
    PIDConfig pidConfig = {
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .outputMin = PID_OUTPUT_MIN,
        .outputMax = PID_OUTPUT_MAX
    };
    pid_init(&pidConfig);

    // Load target temperature limits
    float tempMin, tempMax;
    storage_get_temp_limits(&tempMin, &tempMax);
    pid_set_temp_limits(tempMin, tempMax);

    // Load safety trip limits
    float safetyMin, safetyMax;
    storage_get_safety_temp_limits(&safetyMin, &safetyMax);
    temp_safety_set_limits(safetyMin, safetyMax);

    // Load control settings
    pid_set_switchover(storage_get_switchover());
    float ffHeat, ffCool;
    storage_get_feedforward(&ffHeat, &ffCool);
    pid_set_feedforward(ffHeat, ffCool);
    pid_set_ambient(storage_get_ambient());
    pid_set_body_heat(storage_get_body_heat());
    pid_set_integral_clamp(storage_get_integral_clamp());

    // Load saved target temperature
    float savedTarget = storage_get_target_temp();
    pid_set_setpoint(savedTarget);

    // Initialize scheduler
    scheduler_init();

    // Initialize thermal alarm
    thermal_alarm_init();

    // Initialize custom profile
    custom_profile_init();
    sleep_session_init();
    crash_log_observe(sleep_mode() == MODE_ON);

    // Initialize WiFi
    wifi_init();

    // Initialize web server
    web_server_init();
    web_server_start();

    xTaskCreatePinnedToCore(historyTask, "HistorySave", 4096, nullptr, 1, nullptr, 0);

    // Create FreeRTOS tasks
    // Core 0: WiFi stack, AsyncTCP (priority 10), networking
    // Core 1: Control tasks + Arduino loop() — isolated from network activity
    // This prevents heavy web traffic (e.g., serving the UI page) from starving
    // control tasks and triggering a task watchdog reset.
    xTaskCreatePinnedToCore(
        tempTask,
        "TempTask",
        TASK_STACK_TEMP,
        NULL,
        TASK_PRIORITY_TEMP,
        &tempTaskHandle,
        1  // Core 1 — isolated from WiFi/network
    );

    xTaskCreatePinnedToCore(
        pidTask,
        "PIDTask",
        TASK_STACK_PID,
        NULL,
        TASK_PRIORITY_PID,
        &pidTaskHandle,
        1  // Core 1 — isolated from WiFi/network
    );

    xTaskCreatePinnedToCore(
        schedulerTask,
        "SchedTask",
        TASK_STACK_SCHED,
        NULL,
        TASK_PRIORITY_SCHED,
        &schedulerTaskHandle,
        1  // Core 1 — isolated from WiFi/network
    );

    sys_log(LOG_INFO, "System initialized");
    sys_log(LOG_INFO, "IP: %s", wifi_get_ip().c_str());
    sys_log(LOG_INFO, "Target: %.1f°C, Mode: %d", savedTarget, sleep_mode());
}

static void sampleHistory() {
    static unsigned long lastHistoryLog = 0;
    static unsigned long lastAmbientLog = 0;

    // Record missing measurements explicitly; time still passes during a sensor outage.
    if (millis() - lastHistoryLog >= TEMP_HISTORY_INTERVAL_MS) {
        lastHistoryLog = millis();
        float temp = temperature_get_cached();
        float ambientReading = temperature_get_ambient();
        ActuatorState state = actuators_get_state();
        temp_history_add(temp, pid_get_setpoint(), state.peltierDuty, uint8_t(state.peltierMode),
                         pid_get_occupied(), ambientReading);
    }

    // Log ambient temperature every minute
    if (millis() - lastAmbientLog >= AMBIENT_HISTORY_INTERVAL_MS) {
        lastAmbientLog = millis();
        ambient_history_add(temperature_get_ambient());
    }
}

void loop() {
    sampleHistory();
    web_server_loop();
    // Handle WiFi connection state
    wifi_loop();

    // Periodic diagnostics every 10 seconds
    static unsigned long lastDiag = 0;
    if (millis() - lastDiag > 10000) {
        lastDiag = millis();
        crash_log_observe(sleep_mode() == MODE_ON);
        WiFiState wstate = wifi_get_state();
        const char* stateNames[] = {"DISCONNECTED", "AP_MODE", "CONNECTING", "CONNECTED"};
        Serial.printf("[DIAG] uptime=%lus wifi=%s ip=%s rssi=%d heap=%u\n",
            millis() / 1000,
            stateNames[wstate],
            wifi_get_ip().c_str(),
            wifi_get_rssi(),
            ESP.getFreeHeap());
        if (wstate == WIFI_STATE_CONNECTED) {
            Serial.printf("[DIAG] http://eightsleep.local or http://%s\n", wifi_get_ip().c_str());
        }
    }

    // Blink status LED based on state
    static unsigned long lastBlink = 0;
    if (millis() - lastBlink > STATUS_LED_BLINK_MS) {
        lastBlink = millis();

        if (safetyTripped) {
            // Fast blink when safety tripped
            status_led_toggle();
        } else if (wifi_is_connected()) {
            // Solid on when connected
            status_led_set(true);
        } else if (wifi_get_state() == WIFI_STATE_AP_MODE) {
            // Slow blink in AP mode
            status_led_toggle();
        } else {
            // Off when disconnected
            status_led_set(false);
        }
    }

    // Update OLED display
    static unsigned long lastDisplayUpdate = 0;
    if (millis() - lastDisplayUpdate > DISPLAY_UPDATE_MS) {
        lastDisplayUpdate = millis();
        display_update();
    }

    // Short delay - DNS captive portal needs frequent processing in AP mode
    delay(10);
}

// Temperature reading task
static void tempTask(void* parameter) {
    sys_log(LOG_INFO, "TempTask started");

    while (true) {
        // Request async temperature reading (broadcast to all sensors)
        temperature_request_reading();

        // Wait for conversion (750ms for 12-bit)
        vTaskDelay(pdMS_TO_TICKS(800));

        // Read all sensors, then get primary and check temperature safety immediately
        // before acquiring PID/actuator housekeeping locks.
        temperature_read_all();
        float temp = temperature_get_cached();
        if (!isnan(temp)) checkSafety(temp);

        // If ambient sensor is connected, auto-update PID ambient
        float ambientReading = temperature_get_ambient();
        if (!isnan(ambientReading)) {
            pid_set_ambient(ambientReading);
        }

        // Update pump tachometer and runoff timer
        actuators_update_tach();
        actuators_update_runoff();
        if (pump_has_failed() && pump_is_running())
            pump_clear_failure();

        // Total cycle time ~1 second
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

// PID control task
static void pidTask(void* parameter) {
    sys_log(LOG_INFO, "PIDTask started");

    TickType_t lastWakeTime = xTaskGetTickCount();

    while (true) {
        thermal_alarm_tick_pin();
        float currentTemp = temperature_get_cached();
        OperatingMode mode = sleep_mode();

        // === SYSTEM OFF / ERROR STATE ===
        if (mode == MODE_OFF || safetyTripped || pump_has_failed() || isnan(currentTemp)) {
            actuators_enable(false);
            pid_enable(false);
        } 
        // === SYSTEM ON - RESOLVE TARGET TEMPERATURE ===
        else {
            sleep_control_tick(currentTemp);
        }

        // Run at fixed interval
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(PID_SAMPLE_TIME_MS));
    }
}

// Scheduler task
static void schedulerTask(void* parameter) {
    sys_log(LOG_INFO, "SchedTask started");

    while (true) {
        thermal_alarm_loop();
        sleep_session_tick();
        static uint32_t lastSchedule = 0;
        if (uint32_t(millis() - lastSchedule) >= SCHEDULE_CHECK_INTERVAL_MS) {
            lastSchedule = millis();
            scheduler_loop();
            custom_profile_loop();
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// Safety check
static void checkSafety(float temp) {
    float safeMin, safeMax;
    temp_safety_get_limits(&safeMin, &safeMax);

    if (temp < safeMin || temp > safeMax) {
        if (!safetyTripped) {
            actuators_emergency_stop();
            safetyTripped = true;
            sys_log(LOG_ERROR, "SAFETY: temp out of range: %.1f°C", temp);
        }
    } else {
        // Allow recovery if temp is back in range
        if (safetyTripped && temp > safeMin && temp < safeMax) {
            sys_log(LOG_INFO, "SAFETY: temperature recovered");
            actuators_clear_temp_inhibit();
            safetyTripped = false;
        }
    }
}
