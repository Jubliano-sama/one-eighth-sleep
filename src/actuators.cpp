#include "actuators.h"
#include "config.h"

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

// Interrupt handler for tachometer
static void IRAM_ATTR tachISR() {
    tachPulseCount++;
}

void actuators_init(void) {
    // Configure H-bridge enable pins as outputs
    pinMode(PIN_PELTIER_R_EN, OUTPUT);
    pinMode(PIN_PELTIER_L_EN, OUTPUT);
    digitalWrite(PIN_PELTIER_R_EN, LOW);
    digitalWrite(PIN_PELTIER_L_EN, LOW);

    // Configure PWM channels for Peltier only
    ledcSetup(PWM_CH_PELTIER_HEAT, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcSetup(PWM_CH_PELTIER_COOL, PWM_FREQUENCY, PWM_RESOLUTION);

    // Attach PWM channels to pins
    ledcAttachPin(PIN_PELTIER_RPWM, PWM_CH_PELTIER_HEAT);
    ledcAttachPin(PIN_PELTIER_LPWM, PWM_CH_PELTIER_COOL);

    // Initialize PWM outputs to 0
    ledcWrite(PWM_CH_PELTIER_HEAT, 0);
    ledcWrite(PWM_CH_PELTIER_COOL, 0);

    // Configure fan and pump as simple GPIO outputs
    pinMode(PIN_FAN, OUTPUT);
    pinMode(PIN_PUMP, OUTPUT);
    digitalWrite(PIN_FAN, LOW);
    digitalWrite(PIN_PUMP, LOW);

    // Configure tachometer input with internal pullup (open collector)
    pinMode(PIN_PUMP_TACH, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_PUMP_TACH), tachISR, FALLING);

    // Status LED
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    lastTachUpdate = millis();

    Serial.println("[Actuators] Initialized");
}

void actuators_enable(bool enable) {
    state.enabled = enable;

    if (enable) {
        // Enable H-bridge
        digitalWrite(PIN_PELTIER_R_EN, HIGH);
        digitalWrite(PIN_PELTIER_L_EN, HIGH);
        Serial.println("[Actuators] Enabled");
    } else {
        // Disable H-bridge and stop all outputs
        digitalWrite(PIN_PELTIER_R_EN, LOW);
        digitalWrite(PIN_PELTIER_L_EN, LOW);
        ledcWrite(PWM_CH_PELTIER_HEAT, 0);
        ledcWrite(PWM_CH_PELTIER_COOL, 0);
        digitalWrite(PIN_FAN, LOW);
        digitalWrite(PIN_PUMP, LOW);
        state.peltierMode = PELTIER_OFF;
        state.peltierDuty = 0;
        state.fanOn = false;
        state.pumpOn = false;
        Serial.println("[Actuators] Disabled");
    }
}

bool actuators_is_enabled(void) {
    return state.enabled;
}

void peltier_set_power(int16_t power) {
    if (!state.enabled || state.pumpFailed) {
        return;
    }

    // Clamp power to valid range
    if (power > 255) power = 255;
    if (power < -255) power = -255;

    if (power > 0) {
        // Heating mode
        state.peltierMode = PELTIER_HEATING;
        state.peltierDuty = (uint8_t)power;
        ledcWrite(PWM_CH_PELTIER_COOL, 0);
        ledcWrite(PWM_CH_PELTIER_HEAT, state.peltierDuty);
    } else if (power < 0) {
        // Cooling mode
        state.peltierMode = PELTIER_COOLING;
        state.peltierDuty = (uint8_t)(-power);
        ledcWrite(PWM_CH_PELTIER_HEAT, 0);
        ledcWrite(PWM_CH_PELTIER_COOL, state.peltierDuty);
    } else {
        // Off
        state.peltierMode = PELTIER_OFF;
        state.peltierDuty = 0;
        ledcWrite(PWM_CH_PELTIER_HEAT, 0);
        ledcWrite(PWM_CH_PELTIER_COOL, 0);
    }
}

PeltierMode peltier_get_mode(void) {
    return state.peltierMode;
}

uint8_t peltier_get_duty(void) {
    return state.peltierDuty;
}

void fan_set(bool on) {
    if (!state.enabled && on) {
        return;
    }

    state.fanOn = on;
    digitalWrite(PIN_FAN, on ? HIGH : LOW);
}

bool fan_is_on(void) {
    return state.fanOn;
}

void pump_set(bool on) {
    if (!state.enabled && on) {
        return;
    }

    if (on && !state.pumpOn) {
        // Starting pump - record start time for grace period
        pumpStartTime = millis();
        pumpFailStartTime = 0;  // Reset failure timer
    }

    state.pumpOn = on;
    digitalWrite(PIN_PUMP, on ? HIGH : LOW);
}

bool pump_is_on(void) {
    return state.pumpOn;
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

        // Pump failure detection
        if (state.pumpOn && !state.pumpFailed) {
            // Check if past startup grace period
            bool pastGrace = (now - pumpStartTime) > PUMP_STARTUP_GRACE_MS;

            if (pastGrace && currentRpm < PUMP_RPM_MIN) {
                // Pump should be running but isn't
                if (pumpFailStartTime == 0) {
                    pumpFailStartTime = now;
                } else if ((now - pumpFailStartTime) > PUMP_FAIL_TIMEOUT_MS) {
                    // Pump has failed - disable Peltier immediately
                    state.pumpFailed = true;
                    Serial.println("[Actuators] PUMP FAILURE DETECTED - Disabling Peltier");
                    ledcWrite(PWM_CH_PELTIER_HEAT, 0);
                    ledcWrite(PWM_CH_PELTIER_COOL, 0);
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
    Serial.println("[Actuators] Pump failure cleared");
}

ActuatorState actuators_get_state(void) {
    return state;
}

void actuators_emergency_stop(void) {
    Serial.println("[Actuators] EMERGENCY STOP");

    // Immediately disable everything
    digitalWrite(PIN_PELTIER_R_EN, LOW);
    digitalWrite(PIN_PELTIER_L_EN, LOW);
    ledcWrite(PWM_CH_PELTIER_HEAT, 0);
    ledcWrite(PWM_CH_PELTIER_COOL, 0);
    digitalWrite(PIN_FAN, LOW);
    digitalWrite(PIN_PUMP, LOW);

    state.enabled = false;
    state.peltierMode = PELTIER_OFF;
    state.peltierDuty = 0;
    state.fanOn = false;
    state.pumpOn = false;
}

void status_led_set(bool on) {
    digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
}

void status_led_toggle(void) {
    digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
}
