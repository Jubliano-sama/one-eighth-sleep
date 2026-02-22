#include "actuators.h"
#include "config.h"
#include "sys_log.h"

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
static volatile uint32_t tachPulseCount = 0;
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

// Interrupt handler for tachometer
static void IRAM_ATTR tachISR() {
    tachPulseCount++;
}

void actuators_init(void) {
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

    // Now safe to enable H-bridge - both PWM outputs are confirmed zero
    digitalWrite(PIN_PELTIER_R_EN, HIGH);
    digitalWrite(PIN_PELTIER_L_EN, HIGH);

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

    sys_log(LOG_INFO, "Actuators initialized");
}

void actuators_enable(bool enable) {
    bool wasEnabled = state.enabled;
    state.enabled = enable;

    if (enable) {
        // Cancel any pending runoff since we're active again
        if (inRunoff) {
            inRunoff = false;
            digitalWrite(PIN_COOLING_SYSTEM, HIGH);
        }
        if (!wasEnabled) sys_log(LOG_INFO, "Actuators enabled");
    } else {
        // Stop Peltier PWM immediately
        ledcWrite(PWM_CH_RPWM, 0);
        ledcWrite(PWM_CH_LPWM, 0);
        state.peltierMode = PELTIER_OFF;
        state.peltierDuty = 0;

        // Start pump/fan runoff if they were running (ramp down over 30s)
        if (wasEnabled && state.pumpOn && !inRunoff) {
            inRunoff = true;
            runoffStartTime = millis();
            sys_log(LOG_INFO, "Pump runoff started (30s ramp-down)");
        } else if (!state.pumpOn) {
            digitalWrite(PIN_COOLING_SYSTEM, LOW);
            state.fanOn = false;
            state.pumpOn = false;
        }

        if (wasEnabled) sys_log(LOG_INFO, "Actuators disabled");
    }
}

void actuators_update_runoff(void) {
    if (!inRunoff) return;

    uint32_t elapsed = millis() - runoffStartTime;

    if (elapsed >= pumpRunoffMs) {
        inRunoff = false;
        if (!state.enabled) {
            digitalWrite(PIN_COOLING_SYSTEM, LOW);
            state.fanOn = false;
            state.pumpOn = false;
            sys_log(LOG_INFO, "Pump runoff complete");
        }
    }
}

void peltier_set_power(int16_t power) {
    if (!state.enabled || (state.pumpFailed && !pumpSafetyBypassed)) {
        return;
    }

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
    if (!state.enabled && on) {
        return;
    }

    if (on && !state.pumpOn) {
        // Starting cooling system - record start time for grace period
        pumpStartTime = millis();
        pumpFailStartTime = 0;  // Reset failure timer
    }

    state.pumpOn = on;
    state.fanOn = on; // Sync fan state
    digitalWrite(PIN_COOLING_SYSTEM, on ? HIGH : LOW);
}

void actuators_update_tach(void) {
    uint32_t now = millis();
    uint32_t elapsed = now - lastTachUpdate;

    if (elapsed >= TACH_UPDATE_INTERVAL_MS) {
        // Read and reset pulse count atomically
        noInterrupts();
        uint32_t pulses = tachPulseCount;
        tachPulseCount = 0;
        interrupts();

        // Calculate RPM: (pulses / elapsed_seconds) * 60 / pulses_per_rev
        // = (pulses * 60000) / (elapsed_ms * pulses_per_rev)
        currentRpm = (uint16_t)((pulses * 60000UL) / (elapsed * TACH_PULSES_PER_REV));
        state.pumpRpm = currentRpm;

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
                    sys_log(LOG_ERROR, "Pump failure detected - disabling Peltier");
                    ledcWrite(PWM_CH_RPWM, 0);
                    ledcWrite(PWM_CH_LPWM, 0);
                    state.peltierMode = PELTIER_OFF;
                    state.peltierDuty = 0;
                }
            } else {
                // Pump is running, reset failure timer
                pumpFailStartTime = 0;
            }
        }

        lastTachUpdate = now;
    }
}

uint16_t pump_get_rpm(void) {
    return currentRpm;
}

bool pump_is_running(void) {
    return currentRpm >= PUMP_RPM_MIN;
}

bool pump_has_failed(void) {
    return state.pumpFailed;
}

void pump_clear_failure(void) {
    state.pumpFailed = false;
    pumpFailStartTime = 0;
    sys_log(LOG_INFO, "Pump failure cleared");
}

void pump_safety_set_bypass(bool bypass) {
    pumpSafetyBypassed = bypass;
    if (bypass) {
        // Clear any existing failure when bypassing
        state.pumpFailed = false;
        pumpFailStartTime = 0;
        sys_log(LOG_INFO, "Pump safety bypassed");
    } else {
        sys_log(LOG_INFO, "Pump safety re-enabled");
    }
}

bool pump_safety_get_bypass(void) {
    return pumpSafetyBypassed;
}

ActuatorState actuators_get_state(void) {
    return state;
}

void actuators_emergency_stop(void) {
    sys_log(LOG_ERROR, "Emergency stop activated");

    // Immediately disable everything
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

void peltier_set_swapped(bool swapped) {
    peltierSwapped = swapped;
    sys_log(LOG_INFO, "Peltier polarity %s", swapped ? "swapped" : "normal");
}

void actuators_set_runoff_ms(uint32_t ms) {
    pumpRunoffMs = ms;
}

uint32_t actuators_get_runoff_ms(void) {
    return pumpRunoffMs;
}

bool peltier_get_swapped(void) {
    return peltierSwapped;
}

void status_led_set(bool on) {
    digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
}

void status_led_toggle(void) {
    digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
}
