#include <Arduino.h>
#include "config.h"
#include "sys_log.h"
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

// Operating modes (must match web_server.cpp)
typedef enum {
    MODE_OFF = 0,
    MODE_ON = 1   // Auto heating/cooling
} OperatingMode;

// External declarations from web_server.cpp
extern OperatingMode web_server_get_mode(void);
extern void web_server_set_mode(OperatingMode mode);
extern unsigned long web_server_get_last_activity(void);
extern unsigned long web_server_get_auto_shutoff_ms(void);

// Task handles
static TaskHandle_t tempTaskHandle = NULL;
static TaskHandle_t pidTaskHandle = NULL;
static TaskHandle_t schedulerTaskHandle = NULL;

// Safety flags
static bool safetyTripped = false;
static bool pumpFailure = false;

// Forward declarations
static void tempTask(void* parameter);
static void pidTask(void* parameter);
static void schedulerTask(void* parameter);
static void checkSafety(float temp);
static void controlLoop(float temp);

void setup() {
    Serial.begin(115200);
    delay(1000);

    sys_log_init();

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
    temp_history_init();

    // Load persistent logs now that SPIFFS is available
    sys_log_load_persistent();

    // Initialize actuators (PWM, GPIO)
    actuators_init();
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

    // Load saved mode
    OperatingMode savedMode = (OperatingMode)storage_get_mode();
    web_server_set_mode(savedMode);

    // Initialize scheduler
    scheduler_init();

    // Initialize thermal alarm
    thermal_alarm_init();

    // Initialize custom profile
    custom_profile_init();

    // Initialize WiFi
    wifi_init();

    // Initialize web server
    web_server_init();
    web_server_start();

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
    sys_log(LOG_INFO, "Target: %.1f°C, Mode: %d", savedTarget, savedMode);
}

void loop() {
    // Handle WiFi connection state
    wifi_loop();

    // Periodic diagnostics every 10 seconds
    static unsigned long lastDiag = 0;
    if (millis() - lastDiag > 10000) {
        lastDiag = millis();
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

    // NTP sync when connected - immediately on first connect, then hourly
    static unsigned long lastNtpSync = 0;
    if (wifi_is_connected() && (lastNtpSync == 0 || millis() - lastNtpSync > 3600000)) {
        if (scheduler_sync_ntp()) {
            lastNtpSync = millis();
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

    static unsigned long lastHistoryLog = 0;
    static unsigned long lastAmbientLog = 0;
    static unsigned long lastHistorySave = 0;

    while (true) {
        // Request async temperature reading (broadcast to all sensors)
        temperature_request_reading();

        // Wait for conversion (750ms for 12-bit)
        vTaskDelay(pdMS_TO_TICKS(800));

        // Read all sensors, then get primary
        temperature_read_all();
        float temp = temperature_get_cached();

        // If ambient sensor is connected, auto-update PID ambient
        float ambientReading = temperature_get_ambient();
        if (!isnan(ambientReading)) {
            pid_set_ambient(ambientReading);
        }

        // Update pump tachometer and runoff timer
        actuators_update_tach();
        actuators_update_runoff();

        if (!isnan(temp)) {
            // Check safety limits
            checkSafety(temp);

            // Log to temperature history (every TEMP_HISTORY_INTERVAL_MS)
            if (millis() - lastHistoryLog >= TEMP_HISTORY_INTERVAL_MS) {
                lastHistoryLog = millis();
                ActuatorState state = actuators_get_state();
                temp_history_add(temp, pid_get_setpoint(),
                                 state.peltierDuty, (uint8_t)state.peltierMode,
                                 pid_get_occupied() ? 1 : 0,
                                 temperature_get_ambient());
            }
        }

        // Log ambient temperature every minute
        if (millis() - lastAmbientLog >= AMBIENT_HISTORY_INTERVAL_MS) {
            lastAmbientLog = millis();
            if (!isnan(ambientReading)) {
                ambient_history_add(ambientReading);
            }
        }

        // Persist history to flash periodically
        if (millis() - lastHistorySave >= TEMP_HISTORY_SAVE_INTERVAL_MS) {
            lastHistorySave = millis();
            temp_history_save();
        }

        // Total cycle time ~1 second
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

// PID control task
static void pidTask(void* parameter) {
    sys_log(LOG_INFO, "PIDTask started");

    TickType_t lastWakeTime = xTaskGetTickCount();

    while (true) {
        float currentTemp = temperature_get_cached();
        OperatingMode mode = web_server_get_mode();

        // === SHUTOFF CHECKS (all in one place) ===
        
        // Check pump failure (skip if safety bypassed)
        if (pump_has_failed() && !pumpFailure && !pump_safety_get_bypass()) {
            pumpFailure = true;
            sys_log(LOG_ERROR, "Pump failure - stopping system");
        }

        // Check auto-shutoff: requires periodic "ping" (target change, session start) to stay active
        // If no activity within configured time, shut off heating as a safety measure
        unsigned long lastActivity = web_server_get_last_activity();
        if (mode == MODE_ON && lastActivity > 0) {
            if ((millis() - lastActivity) >= web_server_get_auto_shutoff_ms()) {
                sys_log(LOG_WARN, "Heartbeat timeout - shutting off");
                session_save();
                web_server_set_mode(MODE_OFF);
                mode = MODE_OFF;
            }
        }

        // Check thermal alarm auto-shutoff (30 min after wake time)
        if (mode == MODE_ON && thermal_alarm_should_shutoff()) {
            sys_log(LOG_INFO, "Thermal alarm auto-shutoff");
            session_save();
            web_server_set_mode(MODE_OFF);
            mode = MODE_OFF;
        }

        // === SYSTEM OFF / ERROR STATE ===
        if (mode == MODE_OFF || safetyTripped || (pumpFailure && !pump_safety_get_bypass()) || isnan(currentTemp)) {
            actuators_enable(false);
            pid_enable(false);
        } 
        // === SYSTEM ON - RESOLVE TARGET TEMPERATURE ===
        else {
            // Priority order (first non-NaN wins):
            //   1. Thermal Alarm (wake-up warming overrides everything)
            //   2. Custom Profile (if active)
            //   3. Manual target (fallback)
            
            float targetTemp = NAN;
            
            // Priority 1: Thermal alarm
            float alarmTarget = thermal_alarm_get_target();
            if (!isnan(alarmTarget)) {
                targetTemp = alarmTarget;
            }
            // Priority 2: Custom profile
            else {
                float profileTarget = custom_profile_get_target();
                if (!isnan(profileTarget)) {
                    targetTemp = profileTarget;
                }
            }
            // Priority 3: Manual target (always valid, never NaN)
            if (isnan(targetTemp)) {
                targetTemp = pid_get_setpoint();
            }

            // Apply target and run control
            pid_set_setpoint(targetTemp);
            controlLoop(currentTemp);
        }

        // Run at fixed interval
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(PID_SAMPLE_TIME_MS));
    }
}

// Scheduler task
static void schedulerTask(void* parameter) {
    sys_log(LOG_INFO, "SchedTask started");

    while (true) {
        // Update scheduler
        scheduler_loop();

        // Update thermal alarm
        thermal_alarm_loop();

        // Update custom profile
        custom_profile_loop();

        vTaskDelay(pdMS_TO_TICKS(SCHEDULE_CHECK_INTERVAL_MS));
    }
}

// Safety check
static void checkSafety(float temp) {
    if (temp < TEMP_SAFE_MIN || temp > TEMP_SAFE_MAX) {
        if (!safetyTripped) {
            sys_log(LOG_ERROR, "SAFETY: temp out of range: %.1f°C", temp);
            safetyTripped = true;
            actuators_emergency_stop();
        }
    } else {
        // Allow recovery if temp is back in range
        if (safetyTripped && temp > TEMP_SAFE_MIN + 2 && temp < TEMP_SAFE_MAX - 2) {
            sys_log(LOG_INFO, "SAFETY: temperature recovered");
            safetyTripped = false;
        }
    }

    // Check pump status - if pump recovers, clear failure flag
    if (pumpFailure && pump_is_running()) {
        sys_log(LOG_INFO, "SAFETY: pump recovered");
        pumpFailure = false;
        pump_clear_failure();
    }
}

// Main control loop
static void controlLoop(float temp) {
    // Enable actuators
    actuators_enable(true);
    pid_enable(true);

    // Compute PID output (auto heating/cooling based on target)
    float output = pid_compute(temp);

    // Set peltier power
    int16_t power = (int16_t)output;
    peltier_set_power(power);

    // Pump+fan always run while system is active (MODE_ON)
    // They turn off via actuators_enable(false) when mode goes to OFF
    pump_set(true);
}
