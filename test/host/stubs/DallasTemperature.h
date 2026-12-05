#pragma once
#include "Arduino.h"
#include "OneWire.h"

using DeviceAddress = uint8_t[8];
constexpr float DEVICE_DISCONNECTED_C = -127;
struct TestProbe { DeviceAddress rom; float celsius; bool present; };
inline TestProbe hostProbes[] = {{{0x28,1},21.2f,true}, {{0x28,2},19.1f,true}};
struct DallasTemperature {
    explicit DallasTemperature(OneWire*) {}
    void begin() {}
    int getDeviceCount() { return int(hostProbes[0].present) + int(hostProbes[1].present); }
    bool getAddress(DeviceAddress addr, int index) {
        for (auto& probe : hostProbes) {
            if (probe.present && index-- == 0) { memcpy(addr, probe.rom, 8); return true; }
        }
        return false;
    }
    void setResolution(DeviceAddress, int) {}
    void setWaitForConversion(bool) {}
    void requestTemperatures() {}
    float getTempC(DeviceAddress addr) {
        for (auto& probe : hostProbes)
            if (probe.present && !memcmp(probe.rom, addr, 8)) return probe.celsius;
        return DEVICE_DISCONNECTED_C;
    }
};
