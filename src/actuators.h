#ifndef ACTUATORS_H
#define ACTUATORS_H

#include <Arduino.h>

// Operating mode for the peltier
typedef enum {
    PELTIER_OFF,
    PELTIER_HEATING,
    PELTIER_COOLING
} PeltierMode;

// System state structure
typedef struct {
    PeltierMode peltierMode;
    uint8_t peltierDuty;    // 0-255
    bool fanOn;             // Fan on/off
    bool pumpOn;            // Pump on/off
    uint16_t pumpRpm;       // Pump RPM from tachometer
    bool enabled;           // Master enable
    bool pumpFailed;        // Pump failure detected
} ActuatorState;

// Initialize all actuator pins and PWM channels
void actuators_init(void);

// Master enable/disable (safety interlock)
void actuators_enable(bool enable);
bool actuators_is_enabled(void);

// Peltier control
// power: -255 (full cool) to +255 (full heat), 0 = off
void peltier_set_power(int16_t power);
PeltierMode peltier_get_mode(void);
uint8_t peltier_get_duty(void);

// Fan control (on/off)
void fan_set(bool on);
bool fan_is_on(void);

// Pump control (on/off)
void pump_set(bool on);
bool pump_is_on(void);

// Pump tachometer
uint16_t pump_get_rpm(void);
bool pump_is_running(void);  // Returns true if RPM > minimum threshold
bool pump_has_failed(void);  // Returns true if pump failure detected
void pump_clear_failure(void); // Clear pump failure flag

// Get current state (for status reporting)
ActuatorState actuators_get_state(void);

// Emergency stop - immediately disable all outputs
void actuators_emergency_stop(void);

// Status LED control
void status_led_set(bool on);
void status_led_toggle(void);

// Call periodically to update tachometer reading
void actuators_update_tach(void);

#endif // ACTUATORS_H
