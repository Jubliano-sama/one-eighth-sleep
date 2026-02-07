#ifndef CONFIG_H
#define CONFIG_H

// ============================================================================
// DIY Eight Sleep - Configuration
// ============================================================================

// --- Pin Definitions (ESP32-C3) ---

// BTS7960 H-Bridge for Peltier
#define PIN_PELTIER_RPWM    2   // Heat direction PWM
#define PIN_PELTIER_LPWM    3   // Cool direction PWM
#define PIN_PELTIER_R_EN    4   // Right enable
#define PIN_PELTIER_L_EN    5   // Left enable

// Actuators (N-channel MOSFETs - on/off control)
// Fan and Pump are now tied together on a single control pin
#define PIN_COOLING_SYSTEM  7   // Controls both Fan and Pump

// Sensors
#define PIN_ONEWIRE         10  // DS18B20 data pin
#define PIN_PUMP_TACH       9   // Pump tachometer (open collector input)

// Status LED
#define PIN_STATUS_LED      8

// Alarm output (optional buzzer/vibration - HIGH at wake time)
#define PIN_ALARM_OUT       21  // GPIO21 for alarm buzzer/vibration

// 1.8" TFT Display (ST7735 SPI)
#define PIN_TFT_SCLK        0   // SPI Clock
#define PIN_TFT_MOSI        1   // SPI Data (MOSI)
#define PIN_TFT_CS          -1  // Chip Select (Hardware tied to GND/selected)
#define PIN_TFT_DC          20  // Data/Command
#define PIN_TFT_RST         -1  // Reset (tied to ESP EN pin)
#define TFT_WIDTH           160 // Landscape
#define TFT_HEIGHT          128 // Landscape
#define TFT_ROTATION        1   // 1 = Landscape (Standard for 160x128)

// --- PWM Configuration (Peltier only) ---
#define PWM_FREQUENCY       25000   // 25kHz PWM frequency
#define PWM_RESOLUTION      8       // 8-bit resolution (0-255)

// PWM Channels (ESP32 LEDC) - only for Peltier
#define PWM_CH_PELTIER_HEAT 0
#define PWM_CH_PELTIER_COOL 1

// --- Pump Tachometer ---
#define TACH_PULSES_PER_REV 2       // Typical pump has 2 pulses per revolution
#define TACH_UPDATE_INTERVAL_MS 1000 // Update RPM every second

// --- Temperature Limits (Celsius) ---
#define TEMP_MIN            10.0f   // Minimum allowed target
#define TEMP_MAX            40.0f   // Maximum allowed target
#define TEMP_SAFE_MIN       5.0f    // Emergency shutoff if below
#define TEMP_SAFE_MAX       45.0f   // Emergency shutoff if above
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

// --- Auto-Shutoff ---
#define AUTO_SHUTOFF_MS     (12UL * 60 * 60 * 1000)  // 12 hours in milliseconds

// --- Sleep Temperature Profile (evidence-based) ---
// Research: Optimal sleep temp 18-20°C, body cools during sleep, warms before waking
#define SLEEP_TEMP_INITIAL  19.0f   // Cool for sleep onset
#define SLEEP_TEMP_DEEP     18.0f   // Coolest during deep sleep (first 3 hours)
#define SLEEP_TEMP_MID      18.5f   // Mid-sleep temperature
#define SLEEP_TEMP_WAKE     21.0f   // Warm up before waking

// --- WiFi Configuration ---
#define WIFI_AP_SSID        "EightSleep-Setup"
#define WIFI_AP_PASSWORD    "sleepwell"
#define WIFI_HOSTNAME       "eightsleep"
#define WIFI_CONNECT_TIMEOUT_MS 10000

// --- Web Server ---
#define HTTP_PORT           80

// --- Scheduler ---
#define MAX_SCHEDULE_SLOTS  14      // Max schedule entries per week
#define SCHEDULE_CHECK_INTERVAL_MS 30000  // Check schedule every 30s

// --- Thermal Alarm ---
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
#define TEMP_READ_INTERVAL_MS   1000    // Read temperature every 1s
#define STATUS_LED_BLINK_MS     500     // LED blink interval

// --- Temperature History ---
#define TEMP_HISTORY_SIZE       1440     // Store 12 hours at 2 samples/minute
#define TEMP_HISTORY_INTERVAL_MS 30000  // Log every 30 seconds

// --- Display ---
#define DISPLAY_UPDATE_MS       1000    // Update OLED every 1 second

#endif // CONFIG_H
