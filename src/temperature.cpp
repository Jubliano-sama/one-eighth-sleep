#include "temperature.h"
#include "config.h"
#include "sys_log.h"
#include "storage.h"
#include <OneWire.h>
#include <DallasTemperature.h>

static OneWire oneWire(PIN_ONEWIRE);
static DallasTemperature sensors(&oneWire);

static uint8_t sensorCount = 0;
static SensorInfo sensorList[MAX_TEMP_SENSORS];

// Indices into sensorList, -1 if not assigned
static int8_t primaryIdx = -1;
static int8_t ambientIdx = -1;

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

bool temperature_init(void) {
    sensors.begin();

    int deviceCount = sensors.getDeviceCount();
    Serial.printf("[TEMP] getDeviceCount() = %d\n", deviceCount);
    if (deviceCount > MAX_TEMP_SENSORS) deviceCount = MAX_TEMP_SENSORS;
    sensorCount = deviceCount;

    sys_log(LOG_INFO, "Temperature: found %d sensor(s)", deviceCount);

    if (deviceCount == 0) {
        sys_log(LOG_ERROR, "Temperature: no sensors found");
        return false;
    }

    // Enumerate all sensors
    for (uint8_t i = 0; i < sensorCount; i++) {
        DeviceAddress addr;
        if (sensors.getAddress(addr, i)) {
            memcpy(sensorList[i].address, addr, 8);
            sensorList[i].temperature = NAN;
            sensorList[i].role = SENSOR_ROLE_NONE;
            sensorList[i].connected = true;

            sensors.setResolution(addr, 12);

            char addrStr[24];
            temperature_format_address(sensorList[i].address, addrStr, sizeof(addrStr));
            sys_log(LOG_INFO, "Sensor %d: %s", i, addrStr);
        } else {
            sensorList[i].connected = false;
        }
    }

    // Use async mode for non-blocking reads
    sensors.setWaitForConversion(false);

    // Load saved role assignments from storage
    uint8_t primaryAddr[8], ambientAddr[8];
    bool hasPrimary = storage_get_sensor_role(SENSOR_ROLE_PRIMARY, primaryAddr);
    bool hasAmbient = storage_get_sensor_role(SENSOR_ROLE_AMBIENT, ambientAddr);

    for (uint8_t i = 0; i < sensorCount; i++) {
        if (hasPrimary && addressMatch(sensorList[i].address, primaryAddr)) {
            sensorList[i].role = SENSOR_ROLE_PRIMARY;
            primaryIdx = i;
        }
        if (hasAmbient && addressMatch(sensorList[i].address, ambientAddr)) {
            sensorList[i].role = SENSOR_ROLE_AMBIENT;
            ambientIdx = i;
        }
    }

    // If no primary assigned but we have sensors, default to first sensor
    if (primaryIdx < 0 && sensorCount > 0) {
        sensorList[0].role = SENSOR_ROLE_PRIMARY;
        primaryIdx = 0;
        sys_log(LOG_INFO, "Auto-assigned sensor 0 as primary");
    }

    char addrStr[24];
    if (primaryIdx >= 0) {
        temperature_format_address(sensorList[primaryIdx].address, addrStr, sizeof(addrStr));
        sys_log(LOG_INFO, "Primary sensor: %s", addrStr);
    }
    if (ambientIdx >= 0) {
        temperature_format_address(sensorList[ambientIdx].address, addrStr, sizeof(addrStr));
        sys_log(LOG_INFO, "Ambient sensor: %s", addrStr);
    }

    return true;
}

void temperature_request_reading(void) {
    if (sensorCount > 0) {
        // Broadcast convert to all sensors at once
        sensors.requestTemperatures();
    }
}

static float readSensor(uint8_t idx) {
    if (idx >= sensorCount) return NAN;

    float temp = sensors.getTempC(sensorList[idx].address);

    if (temp == DEVICE_DISCONNECTED_C || temp < -50.0f || temp > 100.0f) {
        sensorList[idx].connected = false;
        return NAN;
    }

    sensorList[idx].temperature = temp;
    sensorList[idx].connected = true;
    return temp;
}

void temperature_read_all(void) {
    for (uint8_t i = 0; i < sensorCount; i++) {
        readSensor(i);
    }
}

float temperature_get(void) {
    if (primaryIdx < 0) return NAN;
    return readSensor(primaryIdx);
}

float temperature_get_cached(void) {
    if (primaryIdx < 0) return NAN;
    return sensorList[primaryIdx].temperature;
}

float temperature_get_ambient(void) {
    if (ambientIdx < 0) return NAN;
    return sensorList[ambientIdx].temperature;
}

uint8_t temperature_get_sensor_count(void) {
    return sensorCount;
}

bool temperature_get_sensor_info(uint8_t index, SensorInfo* info) {
    if (index >= sensorCount || !info) return false;
    *info = sensorList[index];
    return true;
}

void temperature_set_role(const uint8_t* address, SensorRole role) {
    // Clear this role from any sensor that has it
    for (uint8_t i = 0; i < sensorCount; i++) {
        if (sensorList[i].role == role) {
            sensorList[i].role = SENSOR_ROLE_NONE;
        }
    }

    // Find the sensor with this address and assign
    for (uint8_t i = 0; i < sensorCount; i++) {
        if (addressMatch(sensorList[i].address, address)) {
            sensorList[i].role = role;

            if (role == SENSOR_ROLE_PRIMARY) primaryIdx = i;
            else if (role == SENSOR_ROLE_AMBIENT) ambientIdx = i;

            // Persist to storage
            storage_set_sensor_role(role, address);

            char addrStr[24];
            temperature_format_address(address, addrStr, sizeof(addrStr));
            const char* roleNames[] = {"none", "primary", "ambient"};
            sys_log(LOG_INFO, "Sensor %s -> %s", addrStr, roleNames[role]);
            return;
        }
    }

    // If role is being cleared (address not found = clear)
    if (role == SENSOR_ROLE_PRIMARY) primaryIdx = -1;
    else if (role == SENSOR_ROLE_AMBIENT) ambientIdx = -1;
}
