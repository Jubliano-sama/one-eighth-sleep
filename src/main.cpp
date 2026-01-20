#include <Arduino.h>
#include "config.h"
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

// Operating modes (must match web_server.cpp)
typedef enum {
    MODE_OFF = 0,
    MODE_ON = 1   // Auto heating/cooling
} OperatingMode;

// External declarations from web_server.cpp
extern OperatingMode web_server_get_mode(void);
extern void web_server_set_mode(OperatingMode mode);
extern unsigned long web_server_get_last_activity(void);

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

    Serial.println("\n========================================");
    Serial.println("  DIY Eight Sleep - Temperature Control");
    Serial.println("========================================\n");

    // Initialize storage first (loads saved settings)
    storage_init();

    // Initialize display
    if (display_init()) {
        display_boot_screen();
    }

    // Initialize temperature history
    temp_history_init();

    // Initialize actuators (PWM, GPIO)
    actuators_init();

    // Initialize temperature sensor
    if (!temperature_init()) {
        Serial.println("[WARN] No temperature sensor found!");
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
    xTaskCreatePinnedToCore(
        tempTask,
        "TempTask",
        TASK_STACK_TEMP,
        NULL,
        TASK_PRIORITY_TEMP,
        &tempTaskHandle,
        0  // Core 0
    );

    xTaskCreatePinnedToCore(
        pidTask,
        "PIDTask",
        TASK_STACK_PID,
        NULL,
        TASK_PRIORITY_PID,
        &pidTaskHandle,
        1  // Core 1
    );

    xTaskCreatePinnedToCore(
        schedulerTask,
        "SchedTask",
        TASK_STACK_SCHED,
        NULL,
        TASK_PRIORITY_SCHED,
        &schedulerTaskHandle,
        0  // Core 0
    );

    Serial.println("\n[Main] System initialized");
    Serial.printf("[Main] IP Address: %s\n", wifi_get_ip().c_str());
    Serial.printf("[Main] Target: %.1f°C, Mode: %d\n", savedTarget, savedMode);
}

void loop() {
    // Handle WiFi connection state
    wifi_loop();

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

    delay(100);
}

// Temperature reading task
static void tempTask(void* parameter) {
    Serial.println("[TempTask] Started");

    static unsigned long lastHistoryLog = 0;

    while (true) {
        // Request async temperature reading
        temperature_request_reading();

        // Wait for conversion (750ms for 12-bit)
        vTaskDelay(pdMS_TO_TICKS(800));

        // Get the reading
        float temp = temperature_get();

        // Update pump tachometer
        actuators_update_tach();

        if (!isnan(temp)) {
            // Check safety limits
            checkSafety(temp);

            // Log to temperature history (every TEMP_HISTORY_INTERVAL_MS)
            if (millis() - lastHistoryLog >= TEMP_HISTORY_INTERVAL_MS) {
                lastHistoryLog = millis();
                ActuatorState state = actuators_get_state();
                temp_history_add(temp, pid_get_setpoint(),
                                 state.peltierDuty, (uint8_t)state.peltierMode);
            }
        }

        // Total cycle time ~1 second
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

// PID control task
static void pidTask(void* parameter) {
    Serial.println("[PIDTask] Started");

    TickType_t lastWakeTime = xTaskGetTickCount();

    while (true) {
        float currentTemp = temperature_get();
        OperatingMode mode = web_server_get_mode();

        // === SHUTOFF CHECKS (all in one place) ===
        
        // Check pump failure
        if (pump_has_failed() && !pumpFailure) {
            pumpFailure = true;
            Serial.println("[Control] Pump failure - stopping system");
        }

        // Check auto-shutoff: requires periodic "ping" (target change, session start) to stay active
        // If no activity within configured time, shut off heating as a safety measure
        unsigned long lastActivity = web_server_get_last_activity();
        if (mode == MODE_ON && lastActivity > 0) {
            if ((millis() - lastActivity) >= AUTO_SHUTOFF_MS) {
                Serial.println("[Control] Heartbeat timeout - no activity, shutting off");
                web_server_set_mode(MODE_OFF);
                mode = MODE_OFF;
            }
        }

        // Check thermal alarm auto-shutoff (30 min after wake time)
        if (mode == MODE_ON && thermal_alarm_should_shutoff()) {
            Serial.println("[Control] Thermal alarm auto-shutoff");
            web_server_set_mode(MODE_OFF);
            mode = MODE_OFF;
        }

        // === SYSTEM OFF / ERROR STATE ===
        if (mode == MODE_OFF || safetyTripped || pumpFailure || isnan(currentTemp)) {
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
    Serial.println("[SchedTask] Started");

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
            Serial.printf("[SAFETY] Temperature out of range: %.1f°C\n", temp);
            safetyTripped = true;
            actuators_emergency_stop();
        }
    } else {
        // Allow recovery if temp is back in range
        if (safetyTripped && temp > TEMP_SAFE_MIN + 2 && temp < TEMP_SAFE_MAX - 2) {
            Serial.println("[SAFETY] Temperature recovered");
            safetyTripped = false;
        }
    }

    // Check pump status - if pump recovers, clear failure flag
    if (pumpFailure && pump_is_running()) {
        Serial.println("[SAFETY] Pump recovered");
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
    peltier_set_power((int16_t)output);

    // Fan and pump should run whenever peltier is active
    static unsigned long pumpOffTime = 0;

    if (output != 0) {
        fan_set(true);
        pump_set(true);
        pumpOffTime = 0;  // Reset off timer
    } else {
        // Keep pump running briefly for circulation
        if (pumpOffTime == 0) {
            pumpOffTime = millis();
        }

        // Run pump for 30 seconds after peltier stops
        if (millis() - pumpOffTime < 30000) {
            pump_set(true);
            fan_set(true);
        } else {
            pump_set(false);
            fan_set(false);
        }
    }
}
