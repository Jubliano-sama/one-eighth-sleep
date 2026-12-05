#include "temperature.h"
#include "config.h"
#include "sys_log.h"
#include "storage.h"
#include <mutex>
#include <OneWire.h>
#include <DallasTemperature.h>

static OneWire oneWire(PIN_ONEWIRE);
static DallasTemperature sensors(&oneWire);

static std::mutex sensorLock;
static uint8_t sensorCount = 0;
static SensorInfo sensorList[MAX_TEMP_SENSORS];

// Indices into sensorList, -1 if not assigned
static int8_t primaryIdx = -1;
static int8_t ambientIdx = -1;
static bool boundPrimaryValid = false;
static uint8_t boundPrimaryAddr[8] = {};

// Bus recovery: track consecutive read failures
static std::mutex readingLock;
static float primaryReading = NAN;
static uint32_t primaryReadMs;
static void publish_primary(float value) {
    std::lock_guard<std::mutex> guard(readingLock);
    primaryReading = value;
    primaryReadMs = millis();
}
static bool primaryFault;
static uint8_t consecutiveFailures = 0;
#define BUS_RECOVERY_THRESHOLD 5   // Attempt recovery after 5 failed reads (~5s)
static uint32_t totalRecoveries = 0;

// Power-cycle the sensor by cutting its GND via MOSFET.
// Returns true if PIN_SENSOR_GND is wired up.
static bool sensor_power_cycle(void) {
#if PIN_SENSOR_GND >= 0
    sys_log(LOG_INFO, "Power-cycling DS18B20 via GND MOSFET");
    digitalWrite(PIN_SENSOR_GND, LOW);  // Cut GND — sensor loses power
    delay(200);                          // Let caps discharge
    digitalWrite(PIN_SENSOR_GND, HIGH); // Restore power
    delay(50);                           // Let sensor boot (~1ms typ, be generous)
    return true;
#else
    return false;
#endif
}

static void sensor_gnd_init(void) {
#if PIN_SENSOR_GND >= 0
    pinMode(PIN_SENSOR_GND, OUTPUT);
    digitalWrite(PIN_SENSOR_GND, HIGH);  // Sensor powered on
#endif
}

static bool addressMatch(const uint8_t* a, const uint8_t* b) {
    for (int i = 0; i < 8; i++) {
        if (a[i] != b[i]) return false;
    }
    return true;
}

void temperature_format_address(const uint8_t* address, char* buf, size_t bufLen) {
    if (bufLen < 24) { buf[0] = '\0'; return; }
    for (int i = 0; i < 8; i++) {
        sprintf(buf + i * 3, "%02X%s", address[i], i < 7 ? ":" : "");
    }
}

static bool enumerate_sensors(int deviceCount, bool allowAutoAssign) {
    std::lock_guard<std::mutex> guard(sensorLock);
    if (deviceCount > MAX_TEMP_SENSORS) deviceCount = MAX_TEMP_SENSORS;
    publish_primary(NAN);
    primaryIdx = ambientIdx = -1;
    memset(sensorList, 0, sizeof(sensorList));
    sensorCount = 0;

    sys_log(LOG_INFO, "Temperature: found %d sensor(s)", deviceCount);

    if (deviceCount == 0) {
        sys_log(LOG_INFO, "Temperature: no sensors found after retries");
        return false;
    }

    for (int busIndex = 0; busIndex < deviceCount; ++busIndex) {
        DeviceAddress addr;
        if (!sensors.getAddress(addr, busIndex)) continue;
        SensorInfo& info = sensorList[sensorCount++];
        memcpy(info.address, addr, sizeof(info.address));
        info.temperature = NAN;
        info.role = SENSOR_ROLE_NONE;
        info.connected = true;
        sensors.setResolution(addr, 12);
    }

    // Use async mode for non-blocking reads
    sensors.setWaitForConversion(false);

    // Load saved role assignments from storage; fall back to any primary ROM already
    // bound during this boot so bus recovery can never substitute another probe.
    uint8_t primaryAddr[8], ambientAddr[8];
    bool hasPrimary = storage_get_sensor_role(SENSOR_ROLE_PRIMARY, primaryAddr);
    if (hasPrimary) {
        boundPrimaryValid = true;
        memcpy(boundPrimaryAddr, primaryAddr, sizeof(boundPrimaryAddr));
    } else if (boundPrimaryValid) {
        hasPrimary = true;
        memcpy(primaryAddr, boundPrimaryAddr, sizeof(primaryAddr));
    }
    bool hasAmbient = storage_get_sensor_role(SENSOR_ROLE_AMBIENT, ambientAddr);

    for (uint8_t i = 0; i < sensorCount; i++) {
        if (hasPrimary && addressMatch(sensorList[i].address, primaryAddr)) {
            sensorList[i].role = SENSOR_ROLE_PRIMARY;
            primaryIdx = i;
        }
        else if (hasAmbient && addressMatch(sensorList[i].address, ambientAddr)) {
            sensorList[i].role = SENSOR_ROLE_AMBIENT;
            ambientIdx = i;
        }
    }

    // Only auto-assign on startup when exactly one unassigned sensor is present.
    // Bind and persist its ROM immediately so a later disconnect stays inhibited
    // rather than promoting an ambient/room probe to primary control.
    if (allowAutoAssign && primaryIdx < 0 && !hasPrimary) {
        int8_t candidate = -1;
        uint8_t unassignedCount = 0;
        for (uint8_t i = 0; i < sensorCount; ++i) {
            if (sensorList[i].connected && sensorList[i].role == SENSOR_ROLE_NONE) {
                candidate = i;
                unassignedCount++;
            }
        }
        if (unassignedCount == 1 && candidate >= 0) {
            sensorList[candidate].role = SENSOR_ROLE_PRIMARY;
            primaryIdx = candidate;
            boundPrimaryValid = true;
            memcpy(boundPrimaryAddr, sensorList[candidate].address, sizeof(boundPrimaryAddr));
            storage_set_sensor_role(SENSOR_ROLE_PRIMARY, boundPrimaryAddr);
        } else if (unassignedCount > 1) {
            sys_log(LOG_ERROR, "Temperature: %u unassigned sensors found — assign primary water sensor in Settings",
                    (unsigned)unassignedCount);
        }
    }

    char addrStr[24];
    if (primaryIdx >= 0) {
        temperature_format_address(sensorList[primaryIdx].address, addrStr, sizeof(addrStr));
        sys_log(LOG_INFO, "Primary sensor: %s", addrStr);
    } else if (hasPrimary) {
        temperature_format_address(primaryAddr, addrStr, sizeof(addrStr));
        sys_log(LOG_INFO, "Primary sensor %s missing — control inhibited", addrStr);
    }
    if (ambientIdx >= 0) {
        temperature_format_address(sensorList[ambientIdx].address, addrStr, sizeof(addrStr));
        sys_log(LOG_INFO, "Ambient sensor: %s", addrStr);
    }

    return primaryIdx >= 0;
}

bool temperature_init(void) {
    sensor_gnd_init();

    // Try to unstick the bus before first begin() — the sensor may be
    // hung from a previous session (soft reset doesn't power-cycle it).
    if (!sensor_power_cycle()) {
        // No MOSFET wired — try bus reset pulses instead
        pinMode(PIN_ONEWIRE, OUTPUT);
        digitalWrite(PIN_ONEWIRE, LOW);
        delay(10);
        pinMode(PIN_ONEWIRE, INPUT_PULLUP);
        delay(1);
    }

    oneWire.begin(PIN_ONEWIRE);
    sensors.begin();

    int deviceCount = sensors.getDeviceCount();
    Serial.printf("[TEMP] getDeviceCount() = %d\n", deviceCount);

    // If no sensors found, retry — power-cycle if MOSFET available,
    // otherwise try progressively longer bus reset pulses
    for (int attempt = 1; deviceCount == 0 && attempt <= 3; attempt++) {
        sys_log(LOG_INFO, "Temperature: no sensors, recovery attempt %d/3", attempt);
        if (!sensor_power_cycle()) {
            pinMode(PIN_ONEWIRE, OUTPUT);
            digitalWrite(PIN_ONEWIRE, LOW);
            delay(10 * attempt);
            pinMode(PIN_ONEWIRE, INPUT_PULLUP);
            delay(5);
        }
        oneWire.begin(PIN_ONEWIRE);
        sensors.begin();
        deviceCount = sensors.getDeviceCount();
        Serial.printf("[TEMP] retry %d: getDeviceCount() = %d\n", attempt, deviceCount);
    }

    return enumerate_sensors(deviceCount, true);
}

// Attempt to recover a hung OneWire bus by bit-banging a reset sequence.
// When a DS18B20 holds the data line LOW (stuck mid-transaction due to
// interrupt-corrupted timing), a normal oneWire.reset() fails because
// it can't pull the line HIGH. This forces the pin LOW long enough to
// override the sensor's drive, then releases and re-initializes.
static bool temperature_bus_recovery(void) {
    totalRecoveries++;
    sys_log(LOG_INFO, "OneWire bus recovery attempt #%u", totalRecoveries);

    // Step 1: Force the data pin LOW for 1ms — this overwhelms whatever
    // the sensor is doing and forces it to see a reset pulse.
    pinMode(PIN_ONEWIRE, OUTPUT);
    digitalWrite(PIN_ONEWIRE, LOW);
    delayMicroseconds(1000);

    // Step 2: Release the bus (external/internal pullup brings it HIGH).
    // The DS18B20 sees the rising edge as end of reset pulse and responds
    // with a presence pulse after 15-60μs.
    pinMode(PIN_ONEWIRE, INPUT_PULLUP);
    delayMicroseconds(500);

    // Step 3: Re-initialize the OneWire library and DallasTemperature
    oneWire.begin(PIN_ONEWIRE);
    sensors.begin();

    int deviceCount = sensors.getDeviceCount();
    sys_log(LOG_INFO, "Bus recovery: found %d sensor(s)", deviceCount);

    if (deviceCount == 0) {
        // Still stuck — try one more aggressive cycle with longer LOW pulse
        pinMode(PIN_ONEWIRE, OUTPUT);
        digitalWrite(PIN_ONEWIRE, LOW);
        delay(10);  // 10ms — well beyond any protocol timing
        pinMode(PIN_ONEWIRE, INPUT_PULLUP);
        delay(1);

        oneWire.begin(PIN_ONEWIRE);
        sensors.begin();
        deviceCount = sensors.getDeviceCount();
        sys_log(LOG_INFO, "Bus recovery (aggressive): found %d sensor(s)", deviceCount);
    }

    // Last resort: power-cycle via MOSFET if available
    if (deviceCount == 0 && sensor_power_cycle()) {
        oneWire.begin(PIN_ONEWIRE);
        sensors.begin();
        deviceCount = sensors.getDeviceCount();
        sys_log(LOG_INFO, "Bus recovery (power cycle): found %d sensor(s)", deviceCount);
    }

    if (deviceCount == 0) {
        sys_log(LOG_INFO, "Bus recovery failed — sensor may need power cycle");
        return false;
    }

    return enumerate_sensors(deviceCount, false);
}

void temperature_request_reading(void) {
    if (sensorCount > 0) {
        sensors.requestTemperatures();
    }
}

static float readSensor(uint8_t idx) {
    if (idx >= sensorCount) return NAN;

    float temp = sensors.getTempC(sensorList[idx].address);

    if (!isfinite(temp) || temp == DEVICE_DISCONNECTED_C || temp < -50.0f || temp > 100.0f) {
        if (idx == primaryIdx) publish_primary(NAN);
        sensorList[idx].temperature = NAN;
        sensorList[idx].connected = false;
        return NAN;
    }

    if (idx == primaryIdx) publish_primary(temp);
    sensorList[idx].temperature = temp;
    sensorList[idx].connected = true;
    return temp;
}

void temperature_read_all(void) {
    bool primarySuccess = false;

    {
        std::lock_guard<std::mutex> guard(sensorLock);
        for (uint8_t i = 0; i < sensorCount; i++) {
            float t = readSensor(i);
            if (i == primaryIdx && isfinite(t)) primarySuccess = true;
        }
    }

    if (primaryFault == primarySuccess) {
        primaryFault = !primarySuccess;
        sys_log(LOG_WARN, primaryFault ? "Water probe lost; control inhibited" : "Water probe recovered");
    }
    if (primarySuccess) {
        consecutiveFailures = 0;
    } else {
        consecutiveFailures++;
        if (consecutiveFailures >= BUS_RECOVERY_THRESHOLD) {
            sys_log(LOG_INFO, "Temperature: %d consecutive failures, attempting bus recovery",
                    consecutiveFailures);
            if (temperature_bus_recovery()) {
                consecutiveFailures = 0;
                // Immediately request a new conversion after recovery
                sensors.requestTemperatures();
            } else {
                // Back off — don't spam recovery attempts every second.
                // Reset counter to half threshold so we retry in a few seconds.
                consecutiveFailures = BUS_RECOVERY_THRESHOLD / 2;
            }
        }
    }
}

float temperature_get(void) {
    std::lock_guard<std::mutex> guard(sensorLock);
    if (primaryIdx < 0) return NAN;
    return readSensor(primaryIdx);
}

float temperature_get_cached(void) {
    std::lock_guard<std::mutex> guard(readingLock);
    return uint32_t(millis() - primaryReadMs) <= 5000 ? primaryReading : NAN;
}

float temperature_get_ambient(void) {
    std::lock_guard<std::mutex> guard(sensorLock);
    if (ambientIdx < 0) return NAN;
    return sensorList[ambientIdx].temperature;
}

uint8_t temperature_get_sensor_count(void) {
    std::lock_guard<std::mutex> guard(sensorLock);
    return sensorCount;
}

bool temperature_get_sensor_info(uint8_t index, SensorInfo* info) {
    std::lock_guard<std::mutex> guard(sensorLock);
    if (index >= sensorCount || !info) return false;
    *info = sensorList[index];
    return true;
}

void temperature_set_role(const uint8_t* address, SensorRole role) {
    std::lock_guard<std::mutex> guard(sensorLock);
    if (role != SENSOR_ROLE_NONE && role != SENSOR_ROLE_PRIMARY && role != SENSOR_ROLE_AMBIENT) return;
    for (uint8_t i = 0; i < sensorCount; ++i) {
        if (!addressMatch(sensorList[i].address, address)) continue;
        if (primaryIdx == i || role == SENSOR_ROLE_PRIMARY) publish_primary(NAN);
        if (primaryIdx == i) {
            primaryIdx = -1;
            boundPrimaryValid = false;
            memset(boundPrimaryAddr, 0, sizeof(boundPrimaryAddr));
            storage_clear_sensor_role(SENSOR_ROLE_PRIMARY);
        }
        if (ambientIdx == i) {
            ambientIdx = -1;
            storage_clear_sensor_role(SENSOR_ROLE_AMBIENT);
        }
        if (role != SENSOR_ROLE_NONE) {
            int8_t& idx = role == SENSOR_ROLE_PRIMARY ? primaryIdx : ambientIdx;
            if (idx >= 0) sensorList[idx].role = SENSOR_ROLE_NONE;
            idx = i;
            if (role == SENSOR_ROLE_PRIMARY) {
                sensorList[i].temperature = NAN;
                boundPrimaryValid = true;
                memcpy(boundPrimaryAddr, address, sizeof(boundPrimaryAddr));
            }
            storage_set_sensor_role(role, address);
        }
        sensorList[i].role = role;
        return;
    }
}
