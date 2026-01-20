#include "temperature.h"
#include "config.h"
#include <OneWire.h>
#include <DallasTemperature.h>

static OneWire oneWire(PIN_ONEWIRE);
static DallasTemperature sensors(&oneWire);
static DeviceAddress sensorAddress;
static float currentTemp = NAN;
static unsigned long lastUpdate = 0;
static bool sensorFound = false;

bool temperature_init(void) {
    sensors.begin();

    int deviceCount = sensors.getDeviceCount();
    Serial.printf("[Temperature] Found %d sensor(s)\n", deviceCount);

    if (deviceCount == 0) {
        Serial.println("[Temperature] ERROR: No sensors found!");
        sensorFound = false;
        return false;
    }

    // Get the address of the first sensor
    if (!sensors.getAddress(sensorAddress, 0)) {
        Serial.println("[Temperature] ERROR: Could not get sensor address");
        sensorFound = false;
        return false;
    }

    // Print sensor address
    Serial.print("[Temperature] Sensor address: ");
    for (int i = 0; i < 8; i++) {
        if (sensorAddress[i] < 16) Serial.print("0");
        Serial.print(sensorAddress[i], HEX);
    }
    Serial.println();

    // Set resolution to 12 bits (0.0625°C resolution)
    sensors.setResolution(sensorAddress, 12);

    // Use async mode for non-blocking reads
    sensors.setWaitForConversion(false);

    sensorFound = true;
    Serial.println("[Temperature] Initialized");
    return true;
}

void temperature_request_reading(void) {
    if (sensorFound) {
        sensors.requestTemperatures();
    }
}

bool temperature_reading_ready(void) {
    if (!sensorFound) return false;
    return sensors.isConversionComplete();
}

float temperature_get(void) {
    if (!sensorFound) {
        return NAN;
    }

    float temp = sensors.getTempC(sensorAddress);

    // Check for valid reading
    if (temp == DEVICE_DISCONNECTED_C || temp < -50.0f || temp > 100.0f) {
        Serial.println("[Temperature] Invalid reading");
        return NAN;
    }

    currentTemp = temp;
    lastUpdate = millis();
    return currentTemp;
}

void temperature_get_address(uint8_t* address) {
    memcpy(address, sensorAddress, 8);
}

bool temperature_is_valid(void) {
    if (!sensorFound) return false;

    // Consider reading invalid if older than 5 seconds
    if (millis() - lastUpdate > 5000) {
        return false;
    }

    return !isnan(currentTemp);
}

unsigned long temperature_last_update(void) {
    return lastUpdate;
}
