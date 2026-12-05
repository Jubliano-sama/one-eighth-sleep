#include "pid.h"
#include "config.h"
#include "temp_safety.h"
#include "sys_log.h"

static float baseSetpoint = TEMP_DEFAULT_TARGET;
static float pidTempMin = TEMP_MIN;
static float pidTempMax = TEMP_MAX;

// Bang-bang to PID switchover threshold (°C from setpoint)
static float switchoverThreshold = 2.5f;

// Feedforward: separate gains for heating (above ambient) and cooling (below ambient)
// Stored as output-units per °C. User sets as %/°C in UI → multiplied by 2.55
static float ffGainHeat = 0.0f;   // Applied when setpoint > ambient
static float ffGainCool = 0.0f;   // Applied when setpoint < ambient
static bool needLastInputInit = true;
static float ambientTemp = 20.0f;
static float ambientEma = NAN;         // EMA-smoothed ambient for FF calculation
static const float AMBIENT_EMA_TAU = 1800.0f;  // 30-minute time constant (seconds)
static unsigned long lastAmbientUpdate = 0;
static float bodyHeatOffset = 14.0f;  // °C added to ambient when occupied
static bool bedOccupied = false;
static float bodyHeatEma = 0.0f;           // EMA-smoothed body heat contribution
static const float BODY_HEAT_EMA_TAU = 300.0f;  // 5-minute time constant (seconds)
static unsigned long lastBodyHeatUpdate = 0;

// Last computed term values (for diagnostics)
static float lastFFTerm = 0.0f;
static float lastPTerm = 0.0f;
static float lastITerm = 0.0f;
static float lastDTerm = 0.0f;
static bool lastBangBang = false;

// Integral clamp: max integral contribution as fraction of output range (0-1)
// Default 0.3 = 30% of output range
static float integralClamp = 0.3f;

#include <mutex>
static std::recursive_mutex pidLock;

static PIDConfig config = {
    .kp = PID_KP,
    .ki = PID_KI,
    .kd = PID_KD,
    .outputMin = PID_OUTPUT_MIN,
    .outputMax = PID_OUTPUT_MAX
};

// Derivative EMA filter coefficient (0-1). Lower = smoother but slower response.
// At 1Hz sample rate, 0.05 gives ~20s effective smoothing window.
static const float dFilterAlpha = 0.05f;

static PIDState state = {
    .setpoint = TEMP_DEFAULT_TARGET,
    .input = 0.0f,
    .output = 0.0f,
    .integral = 0.0f,
    .lastInput = 0.0f,
    .dFiltered = 0.0f,
    .lastTime = 0,
    .enabled = false
};

void pid_init(PIDConfig* cfg) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (cfg && pid_gain_valid(cfg->kp) && pid_gain_valid(cfg->ki) && pid_gain_valid(cfg->kd) &&
        cfg->outputMin >= -255 && cfg->outputMin <= 0 && cfg->outputMax >= 0 && cfg->outputMax <= 255) {
        config = *cfg;
    }

    state.setpoint = TEMP_DEFAULT_TARGET;
    state.input = 0.0f;
    state.output = 0.0f;
    state.integral = 0.0f;
    needLastInputInit = true;
    state.lastInput = 0.0f;
    state.dFiltered = 0.0f;
    state.lastTime = millis();
    state.enabled = false;

    sys_log(LOG_INFO, "PID init: Kp=%.2f Ki=%.2f Kd=%.2f switch=%.1f°C ffH=%.2f ffC=%.2f amb=%.1f°C iClamp=%.0f%%",
            config.kp, config.ki, config.kd, switchoverThreshold, ffGainHeat, ffGainCool, ambientTemp, integralClamp * 100);
}

void pid_apply_target(float setpoint) {
    if (!isfinite(setpoint)) return;
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    // Clamp to valid range
    if (setpoint < pidTempMin) setpoint = pidTempMin;
    if (setpoint > pidTempMax) setpoint = pidTempMax;

    if (setpoint != state.setpoint) {
        sys_log(LOG_INFO, "PID setpoint: %.1f -> %.1f", state.setpoint, setpoint);
        state.setpoint = setpoint;
    }
}

void pid_set_setpoint(float setpoint) {
    if (!isfinite(setpoint)) return;
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    baseSetpoint = constrain(setpoint, pidTempMin, pidTempMax);
    if (!state.enabled) pid_apply_target(baseSetpoint);
}

float pid_get_base_setpoint() {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    return baseSetpoint;
}

float pid_get_setpoint(void) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    return state.setpoint;
}

void pid_enable(bool enable) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (enable && !state.enabled) {
        lastBodyHeatUpdate = 0;
        bodyHeatEma = 0;
        state.integral = 0.0f;
        needLastInputInit = true;
        state.dFiltered = 0.0f;
        state.lastTime = millis();
        sys_log(LOG_INFO, "PID enabled");
    } else if (!enable && state.enabled) {
        state.output = 0.0f;
        sys_log(LOG_INFO, "PID disabled");
    }
    state.enabled = enable;
}

float pid_compute(float input) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (!state.enabled || !isfinite(input)) {
        return 0.0f;
    }

    if (needLastInputInit) {
        state.lastInput = input;
        needLastInputInit = false;
    }
    state.input = input;

    float error = state.setpoint - input;
    float absError = error < 0 ? -error : error;

    // Bang-bang when far from setpoint: full power in the right direction
    if (absError > switchoverThreshold) {
        // Reset PID state so it starts clean when we switch over
        state.integral = 0.0f;
        state.dFiltered = 0.0f;
        state.lastInput = input;
        state.lastTime = millis();

        float output = (error > 0) ? config.outputMax : config.outputMin;
        state.output = output;
        lastBangBang = true;
        lastFFTerm = lastPTerm = lastITerm = lastDTerm = 0.0f;
        return output;
    }

    // PID + feedforward control when close to setpoint
    unsigned long now = millis();
    float dt = (now - state.lastTime) / 1000.0f;  // Convert to seconds

    // Avoid division by zero or very small dt
    if (dt < 0.001f) {
        return state.output;
    }

    state.lastTime = now;

    // Feedforward: use EMA-smoothed ambient (30min tau) and EMA-smoothed body heat (5min tau)
    // to avoid FF output jumps from ambient fluctuations or occupancy toggles
    float smoothedAmbient = isnan(ambientEma) ? ambientTemp : ambientEma;

    // Ramp body heat contribution toward target (occupied ? bodyHeatOffset : 0)
    float bodyHeatTarget = bedOccupied ? bodyHeatOffset : 0.0f;
    unsigned long nowMs = millis();
    float bhDt = (nowMs - lastBodyHeatUpdate) / 1000.0f;
    if (lastBodyHeatUpdate == 0 || bhDt > 60.0f) {
        bodyHeatEma = bodyHeatTarget;  // Initialize or clamp after long gap
    } else if (bhDt > 0.0f) {
        float bhAlpha = bhDt / (BODY_HEAT_EMA_TAU + bhDt);
        bodyHeatEma = bhAlpha * bodyHeatTarget + (1.0f - bhAlpha) * bodyHeatEma;
    }
    lastBodyHeatUpdate = nowMs;

    float effectiveAmbient = smoothedAmbient + bodyHeatEma;
    float tempDiff = state.setpoint - effectiveAmbient;
    float ffTerm = (tempDiff >= 0) ? (ffGainHeat * tempDiff) : (ffGainCool * tempDiff);

    // Proportional term
    float pTerm = config.kp * error;

    // Integral with anti-windup: clamp to configured % of output range
    float maxITerm = integralClamp * config.outputMax;
    state.integral = constrain(state.integral + config.ki * error * dt, -maxITerm, maxITerm);
    float iTerm = state.integral;

    // Derivative term on measurement (not error) to avoid setpoint-change kicks.
    // Negated because rising input means we need less output.
    // EMA low-pass filter smooths the 0.1°C quantization steps.
    float dInput = -(input - state.lastInput) / dt;
    state.dFiltered = dFilterAlpha * dInput + (1.0f - dFilterAlpha) * state.dFiltered;
    float dTerm = config.kd * state.dFiltered;

    state.lastInput = input;

    // Compute output: feedforward + PID correction
    float output = ffTerm + pTerm + iTerm + dTerm;
    if (!isfinite(output)) {
        state.integral = state.dFiltered = state.output = 0;
        needLastInputInit = true;
        return 0;
    }
    if (output > config.outputMax) output = config.outputMax;
    else if (output < config.outputMin) output = config.outputMin;

    state.output = output;
    lastBangBang = false;
    lastFFTerm = ffTerm;
    lastPTerm = pTerm;
    lastITerm = iTerm;
    lastDTerm = dTerm;

    return output;
}

void pid_set_gains(float kp, float ki, float kd) {
    if (!pid_gain_valid(kp) || !pid_gain_valid(ki) || !pid_gain_valid(kd)) return;
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    config.kp = kp;
    config.ki = ki;
    config.kd = kd;

    // Reset state when gains change
    state.integral = 0.0f;
    state.dFiltered = 0.0f;

    sys_log(LOG_INFO, "PID gains: Kp=%.2f Ki=%.2f Kd=%.2f", kp, ki, kd);
}

void pid_get_gains(float* kp, float* ki, float* kd) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (kp) *kp = config.kp;
    if (ki) *ki = config.ki;
    if (kd) *kd = config.kd;
}

void pid_set_switchover(float threshold) {
    if (!isfinite(threshold)) return;
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (threshold < 0.5f) threshold = 0.5f;
    if (threshold > 10.0f) threshold = 10.0f;
    switchoverThreshold = threshold;
    sys_log(LOG_INFO, "Bang-bang/PID switchover: %.1f°C", threshold);
}

float pid_get_switchover(void) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    return switchoverThreshold;
}

void pid_set_feedforward(float heatGain, float coolGain) {
    if (!isfinite(heatGain) || !isfinite(coolGain)) return;
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (heatGain < 0.0f) heatGain = 0.0f;
    if (heatGain > 255.0f) heatGain = 255.0f;
    if (coolGain < 0.0f) coolGain = 0.0f;
    if (coolGain > 255.0f) coolGain = 255.0f;
    ffGainHeat = heatGain;
    ffGainCool = coolGain;
    sys_log(LOG_INFO, "Feedforward: heat=%.1f%%/°C cool=%.1f%%/°C", heatGain / 2.55f, coolGain / 2.55f);
}

void pid_get_feedforward(float* heatGain, float* coolGain) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (heatGain) *heatGain = ffGainHeat;
    if (coolGain) *coolGain = ffGainCool;
}

void pid_set_ambient(float temp, bool immediate) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (!isfinite(temp)) return;
    ambientTemp = temp;

    // Update EMA for FF calculation (30-minute time constant)
    unsigned long now = millis();
    if (immediate || isnan(ambientEma)) {
        ambientEma = temp;  // Initialize on first reading
        lastAmbientUpdate = now;
    } else {
        float dt = (now - lastAmbientUpdate) / 1000.0f;
        if (dt > 0.0f) {
            float alpha = dt / (AMBIENT_EMA_TAU + dt);
            ambientEma = alpha * temp + (1.0f - alpha) * ambientEma;
            lastAmbientUpdate = now;
        }
    }
}

float pid_get_ambient(void) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    return ambientTemp;  // Raw measured value (for display)
}

float pid_get_ambient_ema(void) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    return isnan(ambientEma) ? ambientTemp : ambientEma;
}

void pid_set_body_heat(float offset) {
    if (!isfinite(offset)) return;
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (offset < 0.0f) offset = 0.0f;
    if (offset > 30.0f) offset = 30.0f;
    bodyHeatOffset = offset;
    sys_log(LOG_INFO, "Body heat offset: %.1f°C", offset);
}

float pid_get_body_heat(void) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    return bodyHeatOffset;
}

void pid_set_occupied(bool occupied) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (occupied != bedOccupied) {
        bedOccupied = occupied;
        // Halve integral when occupancy changes — feedforward handles the bulk of the shift,
        // but keep some integral history to avoid starting from scratch
        state.integral *= 0.5f;
        sys_log(LOG_INFO, "Bed %s (effective ambient: %.1f°C)",
                occupied ? "occupied" : "unoccupied",
                ambientTemp + (occupied ? bodyHeatOffset : 0.0f));
    }
}

bool pid_get_occupied(void) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    return bedOccupied;
}

void pid_set_integral_clamp(float clamp) {
    if (!isfinite(clamp)) return;
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (clamp < 0.05f) clamp = 0.05f;
    if (clamp > 1.0f) clamp = 1.0f;
    integralClamp = clamp;
    sys_log(LOG_INFO, "Integral clamp: %.0f%%", clamp * 100);
}

float pid_get_integral_clamp(void) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    return integralClamp;
}

void pid_set_temp_limits(float minTemp, float maxTemp) {
    if (!temp_safety_limits_valid(minTemp, maxTemp)) return;
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    pidTempMin = minTemp;
    pidTempMax = maxTemp;
    // Re-clamp current setpoint if it's now out of range
    baseSetpoint = constrain(baseSetpoint, pidTempMin, pidTempMax);
    pid_apply_target(state.setpoint);
    sys_log(LOG_INFO, "PID temp limits: %.1f - %.1f°C", minTemp, maxTemp);
}

void pid_get_temp_limits(float* minTemp, float* maxTemp) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (minTemp) *minTemp = pidTempMin;
    if (maxTemp) *maxTemp = pidTempMax;
}

void pid_get_terms(float* ff, float* p, float* i, float* d, bool* bangBang) {
    std::lock_guard<std::recursive_mutex> guard(pidLock);
    if (ff) *ff = lastFFTerm;
    if (p) *p = lastPTerm;
    if (i) *i = lastITerm;
    if (d) *d = lastDTerm;
    if (bangBang) *bangBang = lastBangBang;
}
