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

// Peltier control
// power: -255 (full cool) to +255 (full heat), 0 = off
void peltier_set_power(int16_t power);

// Fan and pump share a single GPIO - use pump_set for both
void pump_set(bool on);

// Pump tachometer
uint16_t pump_get_rpm(void);
bool pump_is_running(void);  // Returns true if RPM > minimum threshold
bool pump_flow_permitted();
bool pump_has_failed(void);  // Returns true if pump failure detected
void pump_clear_failure(void); // Clear pump failure flag

// Pump safety bypass
void pump_safety_set_bypass(bool bypass);
bool pump_safety_get_bypass(void);

// Peltier polarity swap (swap heat/cool PWM outputs)
void peltier_set_swapped(bool swapped);
bool peltier_get_swapped(void);

// Get current state (for status reporting)
ActuatorState actuators_get_state(void);

// Emergency stop - immediately disable all outputs
void actuators_emergency_stop(void);
void actuators_clear_temp_inhibit(void);

// Status LED control
void status_led_set(bool on);
void status_led_toggle(void);

// Call periodically to update tachometer reading
void actuators_update_tach(void);

// Call periodically to manage pump runoff after Peltier stops
void actuators_update_runoff(void);

// Configure pump/fan runoff duration after Peltier stops
void actuators_set_runoff_ms(uint32_t ms);
uint32_t actuators_get_runoff_ms(void);

#endif // ACTUATORS_H
