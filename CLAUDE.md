# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

DIY Eight Sleep clone - an ESP32 WROOM-32 based mattress temperature regulation system. Uses a Peltier element with H-bridge for heating/cooling, water pump for circulation, and fan for heat dissipation.

## Build Commands

```bash
# Build firmware
pio run

# Build and upload to device
pio run --target upload

# Monitor serial output (115200 baud)
pio device monitor

# Clean build artifacts
pio run --target clean
```

## Architecture

### Hardware Control Layer
- **actuators.cpp/h**: H-bridge PWM control for Peltier (bidirectional), GPIO on/off for fan/pump, tachometer interrupt for pump RPM
- **temperature.cpp/h**: DS18B20 OneWire sensor driver with async reading

### Control System
- **pid.cpp/h**: PID controller with anti-windup, configurable gains, outputs -255 (full cool) to +255 (full heat)
- **main.cpp**: FreeRTOS task orchestration - three tasks:
  - `tempTask` (Core 0): Temperature reading and tachometer updates
  - `pidTask` (Core 1): Control loop execution at fixed interval
  - `schedulerTask` (Core 0): Schedule and thermal alarm processing

### Scheduling & Features
- **scheduler.cpp/h**: Weekly temperature profiles with day masks, supports instant and ramped transitions, NTP time sync
- **thermal_alarm.cpp/h**: Wake-up warming feature that overrides normal schedule
- **custom_profile.cpp/h**: User-defined temperature curves with hour-based or percentage-based timing

### Connectivity
- **wifi_manager.cpp/h**: AP mode for setup, STA mode for normal operation, mDNS (eightsleep.local)
- **web_server.cpp/h**: REST API endpoints and embedded HTML/JS dashboard (single-page app in PROGMEM)

### Persistence & UI
- **storage.cpp/h**: NVS (Preferences) for settings, PID gains, schedules, WiFi credentials
- **display.cpp/h**: SSD1306 I2C OLED status display
- **temp_history.cpp/h**: Ring buffer for temperature graphing (6 hours @ 1/min)

### Configuration
- **config.h**: Pin definitions, PWM settings, temperature limits, timing constants

## Key Patterns

### Operating Modes
Defined in both main.cpp and web_server.cpp: `MODE_OFF` (0), `MODE_ON` (1)

When ON, the system auto-heats or cools to reach the target temperature.

### Safety
- Temperature bounds checking with emergency stop
- Pump interlock: Peltier disabled if pump not running
- 30-second pump runoff after Peltier stops

### API Endpoints
- `GET /api/status` - Current temperature, target, actuator states, profile info
- `POST /api/target` - Set target temperature
- `POST /api/mode` - Set operating mode
- `GET/POST /api/schedule` - Temperature schedule
- `POST /api/alarm` - Thermal alarm settings
- `GET /api/history` - Temperature history for charting
- `GET/POST /api/profile` - Custom temperature profile

## Pin Mapping (ESP32 WROOM-32)

| Function | GPIO |
|----------|------|
| Peltier RPWM (Heat) | 15 |
| Peltier LPWM (Cool) | 2 |
| H-bridge R_EN | 0 |
| H-bridge L_EN | 4 |
| Fan + Pump | 32 |
| Pump Tachometer | 34 |
| DS18B20 | 26 |
| TFT SCLK (VSPI) | 18 |
| TFT MOSI (VSPI) | 23 |
| TFT DC | 21 |
| TFT CS | 17 |
| TFT RST | 16 |
| Alarm Out | 22 |
| Status LED | 19 |

## Dependencies

Uses mathieucarbou's maintained forks for ESPAsyncWebServer and AsyncTCP (avoids include issues with original me-no-dev versions).

## Development Workflow

### preview.html

**IMPORTANT**: The `preview.html` file in the project root must always mirror the embedded web UI in `web_server.cpp`, both visually and functionally. It provides a simulation environment for testing the UI without hardware.

When making changes to the web UI:
1. Update the embedded HTML/CSS/JS in `web_server.cpp`
2. Mirror all changes to `preview.html`
3. Simulation logic in preview.html should replicate device behavior (PID control, thermal alarm, auto-shutoff, etc.)

Open preview.html directly in a browser to test - 1 second = 1 simulated minute.
