#include "pid.h"
#include "config.h"

static PIDConfig config = {
    .kp = PID_KP,
    .ki = PID_KI,
    .kd = PID_KD,
    .outputMin = PID_OUTPUT_MIN,
    .outputMax = PID_OUTPUT_MAX
};

static PIDState state = {
    .setpoint = TEMP_DEFAULT_TARGET,
    .input = 0.0f,
    .output = 0.0f,
    .integral = 0.0f,
    .lastError = 0.0f,
    .lastTime = 0,
    .enabled = false
};

void pid_init(PIDConfig* cfg) {
    if (cfg != NULL) {
        config = *cfg;
    }

    state.setpoint = TEMP_DEFAULT_TARGET;
    state.input = 0.0f;
    state.output = 0.0f;
    state.integral = 0.0f;
    state.lastError = 0.0f;
    state.lastTime = millis();
    state.enabled = false;

    Serial.printf("[PID] Initialized: Kp=%.2f, Ki=%.2f, Kd=%.2f\n",
                  config.kp, config.ki, config.kd);
}

void pid_set_setpoint(float setpoint) {
    // Clamp to valid range
    if (setpoint < TEMP_MIN) setpoint = TEMP_MIN;
    if (setpoint > TEMP_MAX) setpoint = TEMP_MAX;

    if (setpoint != state.setpoint) {
        Serial.printf("[PID] Setpoint changed: %.1f -> %.1f\n",
                      state.setpoint, setpoint);
        state.setpoint = setpoint;
    }
}

float pid_get_setpoint(void) {
    return state.setpoint;
}

void pid_enable(bool enable) {
    if (enable && !state.enabled) {
        // Enabling - reset state
        state.integral = 0.0f;
        state.lastError = 0.0f;
        state.lastTime = millis();
        Serial.println("[PID] Enabled");
    } else if (!enable && state.enabled) {
        state.output = 0.0f;
        Serial.println("[PID] Disabled");
    }
    state.enabled = enable;
}

bool pid_is_enabled(void) {
    return state.enabled;
}

float pid_compute(float input) {
    if (!state.enabled) {
        return 0.0f;
    }

    unsigned long now = millis();
    float dt = (now - state.lastTime) / 1000.0f;  // Convert to seconds

    // Avoid division by zero or very small dt
    if (dt < 0.001f) {
        return state.output;
    }

    state.input = input;
    state.lastTime = now;

    // Calculate error
    float error = state.setpoint - input;

    // Proportional term
    float pTerm = config.kp * error;

    // Integral term with anti-windup
    state.integral += error * dt;

    // Anti-windup: clamp integral
    float maxIntegral = (config.outputMax - config.outputMin) / (2.0f * config.ki);
    if (state.integral > maxIntegral) state.integral = maxIntegral;
    if (state.integral < -maxIntegral) state.integral = -maxIntegral;

    float iTerm = config.ki * state.integral;

    // Derivative term (on error, with filtering)
    float derivative = (error - state.lastError) / dt;
    float dTerm = config.kd * derivative;

    state.lastError = error;

    // Compute output
    float output = pTerm + iTerm + dTerm;

    // Clamp output
    if (output > config.outputMax) output = config.outputMax;
    if (output < config.outputMin) output = config.outputMin;

    state.output = output;

    return output;
}

void pid_set_gains(float kp, float ki, float kd) {
    config.kp = kp;
    config.ki = ki;
    config.kd = kd;

    // Reset integral when gains change
    state.integral = 0.0f;

    Serial.printf("[PID] Gains updated: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", kp, ki, kd);
}

void pid_get_gains(float* kp, float* ki, float* kd) {
    if (kp) *kp = config.kp;
    if (ki) *ki = config.ki;
    if (kd) *kd = config.kd;
}

void pid_reset_integral(void) {
    state.integral = 0.0f;
    Serial.println("[PID] Integral reset");
}

PIDState pid_get_state(void) {
    return state;
}
