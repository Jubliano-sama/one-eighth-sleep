#include "ff_scan.h"
#include "sleep_session.h"
#include "pid.h"
#include "temperature.h"
#include "actuators.h"
#include "sys_log.h"
#include <mutex>
#include <atomic>
#include <ArduinoJson.h>

static std::mutex scanLock, startLock;

static void save_ff_curve(const FFScanPoint* points, uint8_t count) {
    JsonDocument doc;
    doc["count"] = count;
    JsonArray arr = doc["points"].to<JsonArray>();
    for (uint8_t i = 0; i < count && i < FF_SCAN_MAX_POINTS; i++) {
        JsonObject pt = arr.add<JsonObject>();
        pt["target"] = points[i].target;
        pt["pwr"] = points[i].avgPower;
        pt["amb"] = points[i].avgAmbient;
        pt["temp"] = points[i].avgTemp;
        pt["ff"] = points[i].ff;
        pt["n"] = points[i].samples;
    }
    String json;
    serializeJson(doc, json);
    if (!storage_save_ff_curve(json)) { sys_log(LOG_ERROR, "FF curve save failed"); return; }
    sys_log(LOG_INFO, "FF curve saved: %d points", count);
}

static uint8_t load_ff_curve(FFScanPoint* points, uint8_t maxCount) {
    String json = storage_load_ff_curve();
    if (json.length() == 0) return 0;
    
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, json);
    if (err) {
        sys_log(LOG_ERROR, "FF curve parse error: %s", err.c_str());
        return 0;
    }
    
    uint8_t count = doc["count"] | 0;
    if (count > maxCount) count = maxCount;
    
    JsonArray arr = doc["points"].as<JsonArray>();
    uint8_t i = 0;
    for (JsonObject pt : arr) {
        if (i >= count) break;
        points[i].target = pt["target"] | 0.0f;
        points[i].avgPower = pt["pwr"] | 0.0f;
        points[i].avgAmbient = pt["amb"] | NAN;
        points[i].avgTemp = pt["temp"] | NAN;
        points[i].ff = pt["ff"] | NAN;
        points[i].samples = pt["n"] | 0;
        i++;
    }
    return i;
}

static FFScanPoint results[FF_SCAN_MAX_POINTS];
static uint8_t resultCount = 0;

static bool scanRunning = false;
static std::atomic<bool> scanAbort{false};
static bool scanDone = false;
static uint8_t scanCurrentStep = 0;
static uint8_t scanTotalSteps = 0;
static char scanPhase[12] = "idle";
static uint32_t scanPhaseRemaining = 0;

// Scan parameters (set before task starts)
static float scanFrom, scanTo, scanStep;
static uint32_t scanSettleMs, scanMeasureMs;


static TaskHandle_t scanTaskHandle = NULL;

static void setPhase(const char* phase) {
    std::lock_guard<std::mutex> guard(scanLock);
    strncpy(scanPhase, phase, sizeof(scanPhase) - 1);
    scanPhase[sizeof(scanPhase) - 1] = '\0';
}

static void ffScanTask(void* parameter) {
    (void)parameter;

    sys_log(LOG_INFO, "FF scan started: %.1f to %.1f step %.1f", scanFrom, scanTo, scanStep);

    for (uint8_t si = 0; si < scanTotalSteps && !scanAbort; si++) {
        { std::lock_guard<std::mutex> guard(scanLock); scanCurrentStep = si; }
        float target = scanFrom + si * scanStep;
        if (target > scanTo + 0.01f) break;

        // Set target
        if (!sleep_scan_target(target)) break;

        // Wait to reach target, then settle
        setPhase("reaching");
        const uint32_t reachStart = millis();
        bool reached = false;
        uint32_t settleStart = 0;
        while (!scanAbort) {
            if (!sleep_scan_target(target)) break;
            float temp = temperature_get_cached();
            bool inRange = isfinite(temp) && fabsf(temp - target) <= 0.3f;
            if ((!inRange || !reached) && uint32_t(millis() - reachStart) >= 30 * 60000UL) {
                scanAbort = true;
                sys_log(LOG_ERROR, "FF scan timed out reaching %.1f", target);
                break;
            }
            if (inRange) {
                if (!reached) {
                    reached = true;
                    settleStart = millis();
                    setPhase("settling");
                }
                uint32_t elapsed = millis() - settleStart;
                if (elapsed >= scanSettleMs) break;
                { std::lock_guard<std::mutex> guard(scanLock); scanPhaseRemaining = (scanSettleMs - elapsed) / 1000; }
            } else {
                // Drifted away from target, reset settle timer
                if (reached) {
                    reached = false;
                    setPhase("reaching");
                }
                { std::lock_guard<std::mutex> guard(scanLock); scanPhaseRemaining = scanSettleMs / 1000; }
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        if (scanAbort) break;

        // Measure phase
        setPhase("measuring");
        float sumPower = 0, sumAmbient = 0, sumTemp = 0;
        uint16_t sampleCount = 0;
        uint32_t measureStart = millis();

        while (uint32_t(millis() - measureStart) < scanMeasureMs && !scanAbort) {
            { std::lock_guard<std::mutex> guard(scanLock); scanPhaseRemaining = (scanMeasureMs - uint32_t(millis() - measureStart)) / 1000; }
            if (!sleep_scan_target(target)) break;

            float temp = temperature_get_cached();
            float ambient = temperature_get_ambient();
            ActuatorState astate = actuators_get_state();

            if (astate.enabled && !astate.pumpFailed && pump_flow_permitted() && isfinite(temp) && isfinite(ambient)) {
                float power = (float)astate.peltierDuty * 100.0f / 255.0f;
                if (astate.peltierMode == 2) power = -power;
                else if (astate.peltierMode == 0) power = 0;

                sumPower += power;
                sumAmbient += ambient;
                sumTemp += temp;
                sampleCount++;
            }

            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        if (scanAbort) break;

        // Store result
        std::lock_guard<std::mutex> guard(scanLock);
        FFScanPoint* pt = &results[si];
        pt->target = target;
        pt->samples = sampleCount;
        if (sampleCount > 0) {
            pt->avgPower = sumPower / sampleCount;
            pt->avgAmbient = sumAmbient / sampleCount;
            pt->avgTemp = sumTemp / sampleCount;
            float tempDiff = target - pt->avgAmbient;
            pt->ff = (fabsf(tempDiff) > 0.3f) ? (pt->avgPower / tempDiff) : NAN;
        } else {
            pt->avgPower = 0;
            pt->avgAmbient = NAN;
            pt->avgTemp = NAN;
            pt->ff = NAN;
        }
        resultCount = si + 1;

        sys_log(LOG_INFO, "FF scan step %d: %.1f°C → pwr=%.1f%% amb=%.1f ff=%s",
                si + 1, target, pt->avgPower, pt->avgAmbient,
                isnan(pt->ff) ? "N/A" : String(pt->ff, 2).c_str());
    }

    {
        std::lock_guard<std::mutex> guard(scanLock);
        if (!scanAbort) save_ff_curve(results, resultCount);
        strcpy(scanPhase, "done");
        scanPhaseRemaining = 0;
        scanDone = true;
    }
    sleep_set_scan_active(false);
    {
        std::lock_guard<std::mutex> guard(scanLock);
        scanRunning = false;
        scanTaskHandle = nullptr;
    }
    vTaskDelete(NULL);
}

bool ff_scan_start(float fromTemp, float toTemp, float stepTemp,
                   uint32_t settleMinutes, uint32_t measureMinutes) {
    std::lock_guard<std::mutex> startGuard(startLock);
    {
        std::lock_guard<std::mutex> guard(scanLock);
        if (scanRunning) return false;
        scanAbort = false;
    }
    float lo, hi;
    pid_get_temp_limits(&lo, &hi);
    if (!isfinite(fromTemp) || !isfinite(toTemp) || !isfinite(stepTemp) ||
        fromTemp < lo || toTemp > hi || fromTemp >= toTemp || stepTemp < 0.5f ||
        settleMinutes < 1 || settleMinutes > 60 || measureMinutes < 1 || measureMinutes > 60)
        return false;

    uint8_t steps = (uint8_t)fminf(FF_SCAN_MAX_POINTS, (toTemp - fromTemp) / stepTemp + 1.5f);
    if (steps == 0) return false;

    if (!sleep_set_scan_active(true)) return false;

    std::unique_lock<std::mutex> guard(scanLock);
    // Store params
    scanFrom = fromTemp;
    scanTo = toTemp;
    scanStep = stepTemp;
    scanSettleMs = settleMinutes * 60000UL;
    scanMeasureMs = measureMinutes * 60000UL;
    scanTotalSteps = steps;
    scanCurrentStep = 0;
    resultCount = 0;
    scanRunning = true;
    scanDone = false;
    strcpy(scanPhase, "starting");

    BaseType_t ret = xTaskCreatePinnedToCore(
        ffScanTask,
        "FFScan",
        TASK_STACK_FFSCAN,
        NULL,
        TASK_PRIORITY_FFSCAN,
        &scanTaskHandle,
        0  // Core 0
    );

    if (ret != pdPASS) {
        sys_log(LOG_ERROR, "FF scan: failed to create task");
        scanRunning = false;
        guard.unlock();
        sleep_set_scan_active(false);
        return false;
    }

    return true;
}

void ff_scan_stop(void) {
    std::lock_guard<std::mutex> guard(scanLock);
    scanAbort = true;
}

uint8_t ff_scan_snapshot(FFScanStatus* status, FFScanPoint* out, uint8_t maxCount) {
    std::lock_guard<std::mutex> guard(scanLock);
    status->running = scanRunning;
    status->done = scanDone;
    status->currentStep = scanCurrentStep;
    status->totalSteps = scanTotalSteps;
    strncpy(status->phase, (const char*)scanPhase, sizeof(status->phase));
    status->phaseRemainingSec = scanPhaseRemaining;
    uint8_t count = resultCount;
    if (count > maxCount) count = maxCount;
    memcpy(out, results, count * sizeof(FFScanPoint));
    return count;
}

void ff_scan_init(void) {
    std::lock_guard<std::mutex> guard(scanLock);
    resultCount = load_ff_curve(results, FF_SCAN_MAX_POINTS);
    if (resultCount > 0) {
        scanDone = true;
        sys_log(LOG_INFO, "FF scan: loaded %d points from storage", resultCount);
    }
}
