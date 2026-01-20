# DIY Eight Sleep - ESP32-C3 Temperature Control System

A DIY temperature-controlled mattress pad inspired by Eight Sleep, built on ESP32-C3.

## Quick Start

1. **Hardware**: Connect ESP32-C3 to BTS7960 H-bridge, Peltier, pump, fan, DS18B20
2. **Upload**: `pio run -t upload`
3. **Connect**: Join `EightSleep-Setup` WiFi → Configure network  
4. **Control**: Access http://eightsleep.local

---

## Architecture

```
Web Server → Scheduler/Profiles → PID Controller → Actuators
      ↓              ↓                                  ↓
   Storage ← →  Thermal Alarm  → Alarm Pin (GPIO21)    Peltier/Pump/Fan
```

**Temperature Priority**: Thermal Alarm > Custom Profile > Manual Target

---

## Modules

| Module | Lines | Purpose |
|--------|-------|---------|
| web_server | 1800 | REST API + embedded web UI |
| thermal_alarm | 175 | Wake warming + alarm pin GPIO |
| custom_profile | 350 | 5 temperature profiles |
| pid | 130 | PID controller |
| actuators | 250 | Hardware control |
| storage | 270 | NVS persistence |

---

## Configurable Settings (via Web UI)

| Setting | Range | Default |
|---------|-------|---------|
| PID Kp/Ki/Kd | 0-100 | 50/0.5/10 |
| Pre-alarm | 5-60 min | 20 |
| Auto-shutoff | 10-60 min | 30 |
| Alarm pin duration | 5-300 sec | 60 |
| Session auto-off | 1-24 hrs | 12 |
| Temp limits | 5-45°C | 10-40 |

---

## Alarm Pin (GPIO21)

Optional buzzer/vibration output:
- **Triggers at**: Exact wake time (not pre-warming)
- **Duration**: Configurable 5-300 seconds
- **Dismiss**: Call `thermal_alarm_snooze()` or web UI snooze

---

## Hardware Pins (ESP32-C3)

| GPIO | Function |
|------|----------|
| 2,3 | Peltier PWM |
| 4,5 | Peltier Enable |
| 6 | Fan |
| 7 | Pump |
| 9 | Pump tachometer |
| 10 | DS18B20 sensor |
| 21 | Alarm output |
| 0,1 | I2C (OLED) |

---

## API Endpoints

| Method | Endpoint | Purpose |
|--------|----------|---------|
| GET | `/api/status` | System state |
| POST | `/api/mode` | Start/stop `{mode:0\|1}` |
| POST | `/api/target` | Set temp `{target:20}` |
| POST | `/api/alarm` | Thermal alarm config |
| GET/POST | `/api/settings` | All settings (PID, alarm, limits) |
| GET/POST | `/api/profile` | Temperature profiles |

---

## Code Optimization Notes

### Current State
- **Flash usage**: ~75KB embedded HTML in PROGMEM
- **Pattern**: Single-file modules with init/loop/get/set pattern
- **Async**: All web handlers use ESPAsyncWebServer

### Potential Optimizations

1. **Gzip embedded HTML** - Could reduce flash ~60%
2. **Extract shared CSS** - preview.html & web_server.cpp share ~100 lines
3. **Consolidate storage calls** - Some modules call storage independently

### What's Already Optimized
- PWM uses hardware LEDC channels
- PID runs at 1Hz (sufficient for thermal mass)
- NVS writes only on changes
- Temperature polled at 1Hz

---

## Files

```
src/
├── main.cpp            # Entry + main loop
├── config.h            # Pins & constants
├── web_server.cpp/h    # HTTP + embedded UI
├── scheduler.cpp/h     # Time/NTP
├── thermal_alarm.cpp/h # Wake + alarm pin
├── custom_profile.cpp/h# 5 profiles
├── pid.cpp/h           # Temperature PID
├── actuators.cpp/h     # Peltier/pump/fan
├── temperature.cpp/h   # DS18B20
├── storage.cpp/h       # NVS
└── display.cpp/h       # OLED (optional)

preview.html            # Browser simulation
platformio.ini          # Build config
```

---

## Development

```bash
pio run                 # Build
pio run -t upload       # Flash
pio device monitor      # Serial output
```

### Testing Alarm Pin
1. Open preview.html
2. Enable thermal alarm + alarm pin in Settings
3. Set time to just before wake time
4. Observe alarm pin indicator at exact wake time
