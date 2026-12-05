#ifndef CONFIG_H
#define CONFIG_H

// ============================================================================
// DIY Eight Sleep - Configuration
// ============================================================================

// --- Pin Definitions (ESP32 WROOM-32) ---
// Forbidden: 6-11 (internal flash), 34-39 (input-only, no pullup)
// Strapping pins in use: 0 (R_EN), 15 (RPWM) — firmware drives them LOW first then HIGH, safe at runtime
// Avoid at boot: 5, 12 (strapping pins)
// UART0: 1 (TX), 3 (RX) — left free for serial monitor

// -- Peltier H-Bridge BTS7960 (actuators.cpp) --
#define PIN_PELTIER_RPWM    15  // PWM out: heat direction
#define PIN_PELTIER_LPWM    2   // PWM out: cool direction
#define PIN_PELTIER_R_EN    0   // Digital out: right enable (held HIGH)
#define PIN_PELTIER_L_EN    4   // Digital out: left enable (held HIGH)

// -- Cooling System (actuators.cpp) --
#define PIN_COOLING_SYSTEM  32  // Digital out: fan + pump
#define PIN_PUMP_TACH       34  // Interrupt in: tachometer (open collector, requires external pullup — GPIO 34 is input-only)

// -- Temperature Sensor (temperature.cpp) --
#define PIN_ONEWIRE         26  // 1-Wire: DS18B20
#define PIN_SENSOR_GND      25  // Digital out: MOSFET gate to cut sensor GND (0=off, 1=powered)
                                // Wire: GPIO25 → gate, source → GND, drain → DS18B20 GND
                                // Set to -1 if not wired up (disables power-cycle recovery)

// -- TFT Display (display.cpp) --
#define PIN_TFT_SCLK        18  // SPI clock (VSPI SCLK)
#define PIN_TFT_MOSI        23  // SPI data (VSPI MOSI)
#define PIN_TFT_DC          21  // Digital out: data/command
#define PIN_TFT_CS          17  // Digital out: SPI chip select
#define PIN_TFT_RST         16  // Digital out: display reset
#define TFT_WIDTH           160 // Landscape
#define TFT_HEIGHT          128 // Landscape
#define TFT_ROTATION        1   // 1 = Landscape (Standard for 160x128)

// -- Alarm (thermal_alarm.cpp) --
#define PIN_ALARM_OUT       22  // Digital out: buzzer/vibration

// -- Status LED (actuators.cpp) --
#define PIN_STATUS_LED      19  // Digital out: status indicator

// --- PWM Configuration (Peltier only) ---
#define PWM_FREQUENCY       25000   // 25kHz PWM frequency
#define PWM_RESOLUTION      8       // 8-bit resolution (0-255)

// PWM Channels (ESP32 LEDC)
#define PWM_CH_RPWM         0   // Heat direction
#define PWM_CH_LPWM         1   // Cool direction

// --- Pump Tachometer ---
#define TACH_PULSES_PER_REV 2       // Typical pump has 2 pulses per revolution
#define TACH_UPDATE_INTERVAL_MS 1000 // Update RPM every second

// --- Temperature Defaults (Celsius) ---
#define TEMP_MIN            5.0f    // Factory default target minimum
#define TEMP_MAX            40.0f   // Factory default target maximum
#define TEMP_SAFE_MIN       5.0f    // Factory default emergency shutoff minimum
#define TEMP_SAFE_MAX       45.0f   // Factory default emergency shutoff maximum
#define TEMP_DEFAULT_TARGET 25.0f   // Default target temperature

// --- PID Controller Defaults ---
#define PID_KP              50.0f   // Proportional gain
#define PID_KI              0.5f    // Integral gain
#define PID_KD              10.0f   // Derivative gain
#define PID_SAMPLE_TIME_MS  1000    // PID update interval (1 second)
#define PID_OUTPUT_MIN      -255.0f // Min output (full cool)
#define PID_OUTPUT_MAX      255.0f  // Max output (full heat)

// --- Pump Safety ---
#define PUMP_RPM_MIN        100     // Minimum RPM to consider pump running
#define PUMP_FAIL_TIMEOUT_MS 5000   // Disable Peltier if pump fails for 5 seconds
#define PUMP_STARTUP_GRACE_MS 2000  // Grace period for pump to start
#define PUMP_RUNOFF_MS      30000   // Keep pump/fan running 30s after Peltier stops

// --- Auto-Shutoff ---
#define AUTO_SHUTOFF_MS     (12UL * 60 * 60 * 1000)  // 12 hours in milliseconds

// --- WiFi Configuration ---
#define WIFI_AP_SSID        "EightSleep-Setup"
#define WIFI_AP_PASSWORD    "sleepwell"
#define WIFI_HOSTNAME       "eightsleep"
#define WIFI_AP_RETRY_MS        60000UL
#define WIFI_CONNECT_TIMEOUT_MS 10000

// --- Web Server ---
#define HTTP_PORT           80

// --- Scheduler ---
#define MAX_SCHEDULE_SLOTS  14      // Max schedule entries per week
#define SCHEDULE_CHECK_INTERVAL_MS 30000  // Check schedule every 30s

// --- Thermal Alarm ---
#define ALARM_MAX_MINUTES 720U
#define THERMAL_ALARM_RAMP_MINUTES 20  // Start warming 20 minutes before wake
#define THERMAL_ALARM_SHUTOFF_MINUTES 30  // Auto-shutoff 30 minutes after wake time

// --- Storage (NVS) ---
#define NVS_NAMESPACE       "eightsleep"

// --- Task Priorities (FreeRTOS) ---
#define TASK_PRIORITY_TEMP  3       // Temperature reading
#define TASK_PRIORITY_PID   3       // PID control loop
#define TASK_PRIORITY_SCHED 2       // Scheduler

// --- Task Stack Sizes ---
#define TASK_STACK_TEMP     4096
#define TASK_STACK_PID      4096
#define TASK_STACK_SCHED    4096

// --- Timing ---
#define STATUS_LED_BLINK_MS     500     // LED blink interval

// --- Temperature History ---
#define TEMP_HISTORY_SIZE       4320     // Store 12 hours at 6 samples/minute
#define TEMP_HISTORY_INTERVAL_MS 10000  // Log every 10 seconds
#define TEMP_HISTORY_SAVE_INTERVAL_MS 300000  // Save to flash every 5 minutes

// --- Ambient Temperature History ---
#define AMBIENT_HISTORY_SIZE    720      // Store 12 hours at 1 sample/minute
#define AMBIENT_HISTORY_INTERVAL_MS 60000 // Log every 60 seconds

// --- Sleep Session Export ---
#define SESSION_SLOT_COUNT      5        // Number of save slots
#define SESSION_DOWNSAMPLE      3        // Save every 3rd entry (30s intervals)
#define SESSION_MAX_ENTRIES     1440     // Max entries per session (12h at 30s)

// --- FF Curve Scan ---
#define FF_SCAN_MAX_POINTS      30
#define TASK_STACK_FFSCAN       6144
#define TASK_PRIORITY_FFSCAN    1       // Lowest priority, won't interfere with control

// --- Display ---
#define DISPLAY_UPDATE_MS       1000    // Update OLED every 1 second

#endif // CONFIG_H
