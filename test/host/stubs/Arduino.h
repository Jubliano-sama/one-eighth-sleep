#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
using std::isfinite;
using std::isnan;
struct String : std::string {
    using std::string::string;
    size_t write(uint8_t byte) {
        push_back(char(byte));
        return 1;
    }
    size_t write(const uint8_t* p, size_t n) {
        append((const char*)p, n);
        return n;
    }
    String(const std::string& s) : std::string(s) {}
    String(float n, int digits) {
        char text[32]; snprintf(text, sizeof(text), "%.*f", digits, n); assign(text);
    }
    explicit String(int n) : std::string(std::to_string(n)) {}
};
uint32_t millis();
template <typename T> T constrain(T v, T lo, T hi) {
    return std::clamp(v, lo, hi);
}
enum { LOW = 0, HIGH = 1, OUTPUT = 3 };
inline void pinMode(int, int) {}
inline unsigned hostIoSequence, hostGpioOrder[64]{}, hostPwmOrder[2]{};
inline int hostGpio[64]{};
inline void digitalWrite(int pin, int value) { hostGpio[pin] = value; hostGpioOrder[pin] = ++hostIoSequence; }
struct TestSerial {
    void printf(const char*, ...) {}
};
inline TestSerial Serial;

#define IRAM_ATTR
enum { INPUT_PULLUP, FALLING };
inline int hostPwm[2]{};
inline void ledcSetup(int, int, int) {}
inline void ledcAttachPin(int, int) {}
inline void ledcWrite(int channel, int duty) { hostPwm[channel] = duty; if (duty) hostPwmOrder[channel] = ++hostIoSequence; }
inline int digitalRead(int pin) { return hostGpio[pin]; }
inline int digitalPinToInterrupt(int pin) { return pin; }
inline void (*hostInterrupt[64])(){};
inline void attachInterrupt(int pin, void (*fn)(), int) { hostInterrupt[pin] = fn; }
inline void delay(unsigned) {}
inline void delayMicroseconds(unsigned) {}

using TaskHandle_t = void*;
using BaseType_t = int;
constexpr int pdPASS = 1;
inline void (*hostTaskEntry)(void*);
inline void (*hostOnDelay)(uint32_t);
inline int pdMS_TO_TICKS(unsigned ms) { return ms; }
inline void vTaskDelay(unsigned ms) { if (hostOnDelay) hostOnDelay(ms); }
inline void vTaskDelete(void*) {}
inline int xTaskCreatePinnedToCore(void (*entry)(void*), const char*, unsigned, void*,
                                   unsigned, TaskHandle_t* handle, int) {
    hostTaskEntry = entry;
    *handle = handle;
    return pdPASS;
}
