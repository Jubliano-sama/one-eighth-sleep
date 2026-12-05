#include "actuators.h"
#include "config.h"
#include "sys_log.h"

#include <atomic>
#include <mutex>

static std::mutex actuatorLock;
static bool tempInhibited = false;
static ActuatorState state = {
    .peltierMode = PELTIER_OFF,
    .peltierDuty = 0,
    .fanOn = false,
    .pumpOn = false,
    .pumpRpm = 0,
    .enabled = false,
    .pumpFailed = false
};

// Tachometer pulse counting
static std::atomic<uint32_t> tachPulseCount{0};
static uint32_t lastTachUpdate = 0;
static uint16_t currentRpm = 0;

// Pump failure detection
static uint32_t pumpFailStartTime = 0;
static uint32_t pumpStartTime = 0;
static bool pumpSafetyBypassed = false;

// Peltier polarity swap (swap heat/cool direction)
static bool peltierSwapped = false;

// Pump runoff: keep pump/fan running after Peltier stops to dissipate residual heat
static uint32_t pumpRunoffMs = PUMP_RUNOFF_MS;
static uint32_t runoffStartTime = 0;
static bool inRunoff = false;

static void stop_pwm_locked() {
    ledcWrite(PWM_CH_RPWM, 0);
    ledcWrite(PWM_CH_LPWM, 0);
    state.peltierMode = PELTIER_OFF;
    state.peltierDuty = 0;
}

// Interrupt handler for tachometer
static void IRAM_ATTR tachISR() {
    tachPulseCount.fetch_add(1, std::memory_order_relaxed);
}

void actuators_init(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    // Disable H-bridge FIRST to prevent shoot-through during PWM setup
    pinMode(PIN_PELTIER_R_EN, OUTPUT);
    pinMode(PIN_PELTIER_L_EN, OUTPUT);
    digitalWrite(PIN_PELTIER_R_EN, LOW);
    digitalWrite(PIN_PELTIER_L_EN, LOW);

    // Configure PWM channels with enables LOW (safe)
    ledcSetup(PWM_CH_RPWM, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttachPin(PIN_PELTIER_RPWM, PWM_CH_RPWM);
    ledcWrite(PWM_CH_RPWM, 0);

    ledcSetup(PWM_CH_LPWM, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttachPin(PIN_PELTIER_LPWM, PWM_CH_LPWM);
    ledcWrite(PWM_CH_LPWM, 0);

    // Configure cooling system (Fan + Pump) as digital output
    pinMode(PIN_COOLING_SYSTEM, OUTPUT);
    digitalWrite(PIN_COOLING_SYSTEM, LOW);

    // Configure tachometer input with internal pullup (open collector)
    pinMode(PIN_PUMP_TACH, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_PUMP_TACH), tachISR, FALLING);

    // Status LED
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    lastTachUpdate = millis();
}

void actuators_enable(bool enable) {
    std::unique_lock<std::mutex> guard(actuatorLock);
    if (enable && (tempInhibited || (state.pumpFailed && !pumpSafetyBypassed))) return;
    bool wasEnabled = state.enabled;
    state.enabled = enable;

    if (enable) {
        digitalWrite(PIN_PELTIER_R_EN, HIGH);
        digitalWrite(PIN_PELTIER_L_EN, HIGH);
        // Cancel any pending runoff since we're active again
        if (inRunoff) {
            inRunoff = false;
            digitalWrite(PIN_COOLING_SYSTEM, HIGH);
        }
        guard.unlock();
        if (!wasEnabled) sys_log(LOG_INFO, "Actuators enabled");
    } else {
        digitalWrite(PIN_PELTIER_R_EN, LOW);
        digitalWrite(PIN_PELTIER_L_EN, LOW);
        // Stop Peltier PWM immediately
        stop_pwm_locked();

        // Start pump/fan runoff if they were running (ramp down over 30s)
        bool startRunoff = wasEnabled && state.pumpOn && !inRunoff;
        if (startRunoff) {
            inRunoff = true;
            runoffStartTime = millis();
        } else if (!state.pumpOn) {
            digitalWrite(PIN_COOLING_SYSTEM, LOW);
            state.fanOn = false;
            state.pumpOn = false;
        }

        guard.unlock();
        if (startRunoff) sys_log(LOG_INFO, "Pump runoff started");
        if (wasEnabled) sys_log(LOG_INFO, "Actuators disabled");
    }
}

void actuators_update_runoff(void) {
    std::unique_lock<std::mutex> guard(actuatorLock);
    if (!inRunoff) return;

    uint32_t elapsed = millis() - runoffStartTime;

    if (elapsed >= pumpRunoffMs) {
        inRunoff = false;
        if (!state.enabled) {
            digitalWrite(PIN_COOLING_SYSTEM, LOW);
            state.fanOn = false;
            state.pumpOn = false;
            guard.unlock();
            sys_log(LOG_INFO, "Pump runoff complete");
        }
    }
}

static bool flow_locked() {
    return state.pumpOn && (pumpSafetyBypassed ||
        (currentRpm >= PUMP_RPM_MIN && uint32_t(millis() - lastTachUpdate) <= 3000));
}

bool pump_flow_permitted() {
    std::lock_guard<std::mutex> guard(actuatorLock);
    return flow_locked();
}

void peltier_set_power(int16_t power) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    if (tempInhibited || !state.enabled || (state.pumpFailed && !pumpSafetyBypassed)) {
        return;
    }

    if (!flow_locked()) power = 0;

    // Clamp power to valid range
    if (power > 255) power = 255;
    if (power < -255) power = -255;

    // Stop both PWM outputs before switching direction to avoid shoot-through
    ledcWrite(PWM_CH_RPWM, 0);
    ledcWrite(PWM_CH_LPWM, 0);

    // Select PWM channels (swap reverses heat/cool direction)
    uint8_t heatCh = peltierSwapped ? PWM_CH_LPWM : PWM_CH_RPWM;
    uint8_t coolCh = peltierSwapped ? PWM_CH_RPWM : PWM_CH_LPWM;

    if (power > 0) {
        state.peltierMode = PELTIER_HEATING;
        state.peltierDuty = (uint8_t)power;
        ledcWrite(heatCh, state.peltierDuty);
    } else if (power < 0) {
        state.peltierMode = PELTIER_COOLING;
        state.peltierDuty = (uint8_t)(-power);
        ledcWrite(coolCh, state.peltierDuty);
    } else {
        state.peltierMode = PELTIER_OFF;
        state.peltierDuty = 0;
    }
}

void pump_set(bool on) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    if (on && (tempInhibited || (state.pumpFailed && !pumpSafetyBypassed))) {
        return;
    }

    if (on && !state.pumpOn) {
        // Starting cooling system - record start time for grace period
        pumpStartTime = lastTachUpdate = millis();
        currentRpm = state.pumpRpm = 0;
        tachPulseCount.exchange(0);
        pumpFailStartTime = 0;  // Reset failure timer
    }

    if (!on) {
        stop_pwm_locked();
    }
    state.pumpOn = on;
    state.fanOn = on; // Sync fan state
    digitalWrite(PIN_COOLING_SYSTEM, on ? HIGH : LOW);
}

void actuators_update_tach(void) {
    std::unique_lock<std::mutex> guard(actuatorLock);
    bool failed = false;
    uint32_t now = millis();
    uint32_t elapsed = now - lastTachUpdate;

    if (elapsed >= TACH_UPDATE_INTERVAL_MS) {
        // Read and reset pulse count atomically
        uint32_t pulses = tachPulseCount.exchange(0, std::memory_order_relaxed);

        // Calculate RPM: (pulses / elapsed_seconds) * 60 / pulses_per_rev
        // = (pulses * 60000) / (elapsed_ms * pulses_per_rev)
        uint64_t rpm = uint64_t(pulses) * 60000 / (uint64_t(elapsed) * TACH_PULSES_PER_REV);
        currentRpm = elapsed <= 3000 && rpm <= UINT16_MAX ? uint16_t(rpm) : 0;
        state.pumpRpm = currentRpm;
        if (!pumpSafetyBypassed && currentRpm < PUMP_RPM_MIN && state.peltierDuty) {
            stop_pwm_locked();
        }

        // Pump failure detection (skip if safety bypassed)
        if (state.pumpOn && !state.pumpFailed && !pumpSafetyBypassed) {
            // Check if past startup grace period
            bool pastGrace = (now - pumpStartTime) > PUMP_STARTUP_GRACE_MS;

            if (pastGrace && currentRpm < PUMP_RPM_MIN) {
                // Pump should be running but isn't
                if (pumpFailStartTime == 0) {
                    pumpFailStartTime = now;
                } else if ((now - pumpFailStartTime) > PUMP_FAIL_TIMEOUT_MS) {
                    // Pump has failed - disable Peltier immediately
                    state.pumpFailed = true;
                    failed = true;
                    state.enabled = false;
                    digitalWrite(PIN_PELTIER_R_EN, LOW);
                    digitalWrite(PIN_PELTIER_L_EN, LOW);
                    inRunoff = true;
                    runoffStartTime = now;
                    stop_pwm_locked();
                }
            } else {
                // Pump is running, reset failure timer
                pumpFailStartTime = 0;
            }
        }

        lastTachUpdate = now;
    }
    guard.unlock();
    if (failed) sys_log(LOG_ERROR, "Pump failure detected - disabling Peltier");
}

uint16_t pump_get_rpm(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    return currentRpm;
}

bool pump_is_running(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    return currentRpm >= PUMP_RPM_MIN;
}

bool pump_has_failed(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    return state.pumpFailed;
}

void pump_clear_failure(void) {
    std::unique_lock<std::mutex> guard(actuatorLock);
    state.pumpFailed = false;
    pumpFailStartTime = 0;
    guard.unlock();
    sys_log(LOG_INFO, "Pump failure cleared");
}

void pump_safety_set_bypass(bool bypass) {
    std::unique_lock<std::mutex> guard(actuatorLock);
    pumpSafetyBypassed = bypass;
    if (!flow_locked()) stop_pwm_locked();
    if (bypass) {
        // Clear any existing failure when bypassing
        state.pumpFailed = false;
        pumpFailStartTime = 0;
        guard.unlock();
        sys_log(LOG_INFO, "Pump safety bypassed");
    } else {
        guard.unlock();
        sys_log(LOG_INFO, "Pump safety re-enabled");
    }
}

bool pump_safety_get_bypass(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    return pumpSafetyBypassed;
}

ActuatorState actuators_get_state(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    return state;
}

void actuators_emergency_stop(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    tempInhibited = true;

    // Immediately disable everything
    digitalWrite(PIN_PELTIER_R_EN, LOW);
    digitalWrite(PIN_PELTIER_L_EN, LOW);
    ledcWrite(PWM_CH_RPWM, 0);
    ledcWrite(PWM_CH_LPWM, 0);
    digitalWrite(PIN_COOLING_SYSTEM, LOW);
    inRunoff = false;

    state.enabled = false;
    state.peltierMode = PELTIER_OFF;
    state.peltierDuty = 0;
    state.fanOn = false;
    state.pumpOn = false;
}

void actuators_clear_temp_inhibit(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    tempInhibited = false;
}

void peltier_set_swapped(bool swapped) {
    std::unique_lock<std::mutex> guard(actuatorLock);
    peltierSwapped = swapped;
    guard.unlock();
    sys_log(LOG_INFO, "Peltier polarity %s", swapped ? "swapped" : "normal");
}

void actuators_set_runoff_ms(uint32_t ms) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    pumpRunoffMs = ms;
}

uint32_t actuators_get_runoff_ms(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    return pumpRunoffMs;
}

bool peltier_get_swapped(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    return peltierSwapped;
}

void status_led_set(bool on) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
}

void status_led_toggle(void) {
    std::lock_guard<std::mutex> guard(actuatorLock);
    digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
}
