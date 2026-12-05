#include "temp_safety.h"
#include "config.h"
#include "sys_log.h"
#include <Arduino.h>

#include <mutex>
static std::mutex limitsLock;

static float safetyTempMin = TEMP_SAFE_MIN;
static float safetyTempMax = TEMP_SAFE_MAX;

bool temp_safety_limits_valid(float minTemp, float maxTemp) {
    return minTemp >= 0.0f && maxTemp <= 55.0f && minTemp < maxTemp;
}

bool temp_safety_set_limits(float minTemp, float maxTemp) {
    if (!temp_safety_limits_valid(minTemp, maxTemp)) {
        return false;
    }

    {
        std::lock_guard<std::mutex> guard(limitsLock);
        safetyTempMin = minTemp;
        safetyTempMax = maxTemp;
    }
    sys_log(LOG_INFO, "Safety temp limits: %.1f - %.1f°C", minTemp, maxTemp);
    return true;
}

void temp_safety_get_limits(float* minTemp, float* maxTemp) {
    std::lock_guard<std::mutex> guard(limitsLock);
    if (minTemp) *minTemp = safetyTempMin;
    if (maxTemp) *maxTemp = safetyTempMax;
}
