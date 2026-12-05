#ifndef PID_H
#define PID_H

#include <Arduino.h>

// PID controller configuration
typedef struct {
    float kp;           // Proportional gain
    float ki;           // Integral gain
    float kd;           // Derivative gain
    float outputMin;    // Minimum output value
    float outputMax;    // Maximum output value
} PIDConfig;

// PID controller state
typedef struct {
    float setpoint;     // Target value
    float input;        // Current measured value
    float output;       // Computed output
    float integral;     // Integral accumulator
    float lastInput;    // Previous measurement (for derivative-on-measurement)
    float dFiltered;    // Low-pass filtered derivative
    unsigned long lastTime; // Last computation time
    bool enabled;       // Controller enabled
} PIDState;

// Initialize PID controller with configuration
void pid_init(PIDConfig* config);

// Set the target setpoint
void pid_set_setpoint(float setpoint);
float pid_get_setpoint(void);
float pid_get_base_setpoint();
void pid_apply_target(float target);

// Enable/disable the controller
void pid_enable(bool enable);

// Compute PID output
// Uses bang-bang at full power when far from setpoint,
// switches to PID+feedforward when within the switchover threshold.
// input: current measured value
// Returns: control output (-255 to +255 for peltier)
float pid_compute(float input);

// Update PID gains (for tuning via web UI)
inline bool pid_gain_valid(float gain) { return gain >= 0 && gain <= 10000; }
void pid_set_gains(float kp, float ki, float kd);
void pid_get_gains(float* kp, float* ki, float* kd);

// Target temperature limits (clamped in pid_set_setpoint)
void pid_set_temp_limits(float minTemp, float maxTemp);
void pid_get_temp_limits(float* minTemp, float* maxTemp);

// Bang-bang to PID switchover threshold (°C from setpoint)
void pid_set_switchover(float threshold);
float pid_get_switchover(void);

// Feedforward: separate gains for heating (above ambient) and cooling (below ambient).
// Gains are in output-units per °C. User sets as %/°C in UI → multiplied by 2.55.
void pid_set_feedforward(float heatGain, float coolGain);
void pid_get_feedforward(float* heatGain, float* coolGain);

// Ambient temperature (°C) used by feedforward calculation
void pid_set_ambient(float temp, bool immediate = false);
float pid_get_ambient(void);      // Raw measured value (for display)
float pid_get_ambient_ema(void);  // EMA-smoothed (30min tau, for FF calculation)

// Body heat offset (°C) added to ambient when bed is occupied
void pid_set_body_heat(float offset);
float pid_get_body_heat(void);

// Set occupied state: when true, effective ambient = ambient + bodyHeat
void pid_set_occupied(bool occupied);
bool pid_get_occupied(void);

// Integral clamp: max integral contribution as fraction of output range (0-1)
void pid_set_integral_clamp(float clamp);
float pid_get_integral_clamp(void);

// Get last computed PID term values (for diagnostics display)
// All values in output units (-255 to +255). bangBang = true when in bang-bang mode.
void pid_get_terms(float* ff, float* p, float* i, float* d, bool* bangBang);

#endif // PID_H
