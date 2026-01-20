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
    float lastError;    // Previous error (for derivative)
    unsigned long lastTime; // Last computation time
    bool enabled;       // Controller enabled
} PIDState;

// Initialize PID controller with configuration
void pid_init(PIDConfig* config);

// Set the target setpoint
void pid_set_setpoint(float setpoint);
float pid_get_setpoint(void);

// Enable/disable the controller
void pid_enable(bool enable);
bool pid_is_enabled(void);

// Compute PID output
// input: current measured value
// Returns: control output (-255 to +255 for peltier)
float pid_compute(float input);

// Update PID gains (for tuning via web UI)
void pid_set_gains(float kp, float ki, float kd);
void pid_get_gains(float* kp, float* ki, float* kd);

// Reset integral accumulator (anti-windup)
void pid_reset_integral(void);

// Get current state (for debugging/display)
PIDState pid_get_state(void);

#endif // PID_H
