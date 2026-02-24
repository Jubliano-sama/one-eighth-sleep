#include "ff_scan.h"
#include "pid.h"
#include "temperature.h"
#include "actuators.h"
#include "sys_log.h"
#include <Preferences.h>
#include <ArduinoJson.h>

static Preferences ffPrefs;

static void save_ff_curve(const FFScanPoint* points, uint8_t count) {
    ffPrefs.begin("eightsleep", false);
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
    ffPrefs.putString("ff_curve", json);
    ffPrefs.end();
    sys_log(LOG_INFO, "FF curve saved: %d points", count);
}

static uint8_t load_ff_curve(FFScanPoint* points, uint8_t maxCount) {
    ffPrefs.begin("eightsleep", true);
    String json = ffPrefs.getString("ff_curve", "");
    ffPrefs.end();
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
    return count;
}

// External declarations from web_server.cpp and main.cpp
typedef enum { MODE_OFF = 0, MODE_ON = 1 } OperatingMode;
extern void web_server_set_mode(OperatingMode mode);
extern OperatingMode web_server_get_mode(void);

static FFScanPoint results[FF_SCAN_MAX_POINTS];
static uint8_t resultCount = 0;

static volatile bool scanRunning = false;
static volatile bool scanAbort = false;
static volatile bool scanDone = false;
static volatile uint8_t scanCurrentStep = 0;
static volatile uint8_t scanTotalSteps = 0;
static volatile char scanPhase[12] = "idle";
static volatile uint32_t scanPhaseRemaining = 0;

// Scan parameters (set before task starts)
static float scanFrom, scanTo, scanStep;
static uint32_t scanSettleMs, scanMeasureMs;
static float scanOriginalTarget;
static OperatingMode scanOriginalMode = MODE_OFF;

static TaskHandle_t scanTaskHandle = NULL;

static void setPhase(const char* phase) {
    strncpy((char*)scanPhase, phase, sizeof(scanPhase) - 1);
    ((char*)scanPhase)[sizeof(scanPhase) - 1] = '\0';
}

static void ffScanTask(void* parameter) {
    (void)parameter;

    // Enable system mode for PID control
    web_server_set_mode(MODE_ON);

    sys_log(LOG_INFO, "FF scan started: %.1f to %.1f step %.1f", scanFrom, scanTo, scanStep);

    for (uint8_t si = 0; si < scanTotalSteps && !scanAbort; si++) {
        scanCurrentStep = si;
        float target = scanFrom + si * scanStep;
        if (target > scanTo + 0.01f) break;

        // Set target
        pid_set_setpoint(target);

        // Wait to reach target, then settle
        setPhase("reaching");
        bool reached = false;
        uint32_t settleStart = 0;
        while (!scanAbort) {
            pid_set_setpoint(target);  // Re-apply to prevent override
            float temp = temperature_get_cached();
            if (!isnan(temp) && fabsf(temp - target) <= 0.3f) {
                if (!reached) {
                    reached = true;
                    settleStart = millis();
                    setPhase("settling");
                }
                uint32_t elapsed = millis() - settleStart;
                if (elapsed >= scanSettleMs) break;
                scanPhaseRemaining = (scanSettleMs - elapsed) / 1000;
            } else {
                // Drifted away from target, reset settle timer
                if (reached) {
                    reached = false;
                    setPhase("reaching");
                }
                scanPhaseRemaining = scanSettleMs / 1000;
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        if (scanAbort) break;

        // Measure phase
        setPhase("measuring");
        float sumPower = 0, sumAmbient = 0, sumTemp = 0;
        uint8_t sampleCount = 0;
        uint32_t measureEnd = millis() + scanMeasureMs;

        while (millis() < measureEnd && !scanAbort) {
            scanPhaseRemaining = (measureEnd - millis()) / 1000;
            pid_set_setpoint(target);  // Re-apply

            float temp = temperature_get_cached();
            float ambient = temperature_get_ambient();
            ActuatorState astate = actuators_get_state();

            if (!isnan(temp) && !isnan(ambient)) {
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

    // Restore original target and mode
    pid_set_setpoint(scanOriginalTarget);
    web_server_set_mode(scanOriginalMode);

    if (scanAbort) {
        sys_log(LOG_INFO, "FF scan aborted at step %d/%d, target restored to %.1f",
                scanCurrentStep + 1, scanTotalSteps, scanOriginalTarget);
    } else {
        sys_log(LOG_INFO, "FF scan complete: %d points, target restored to %.1f",
                resultCount, scanOriginalTarget);
        save_ff_curve(results, resultCount);
    }

    setPhase("done");
    scanPhaseRemaining = 0;
    scanRunning = false;
    scanDone = true;
    scanTaskHandle = NULL;
    vTaskDelete(NULL);
}

bool ff_scan_start(float fromTemp, float toTemp, float stepTemp,
                   uint32_t settleMinutes, uint32_t measureMinutes) {
    if (scanRunning) return false;
    if (fromTemp >= toTemp || stepTemp < 0.5f) return false;

    uint8_t steps = (uint8_t)((toTemp - fromTemp) / stepTemp + 1.5f);
    if (steps > FF_SCAN_MAX_POINTS) steps = FF_SCAN_MAX_POINTS;
    if (steps == 0) return false;

    // Store params
    scanFrom = fromTemp;
    scanTo = toTemp;
    scanStep = stepTemp;
    scanSettleMs = settleMinutes * 60000UL;
    scanMeasureMs = measureMinutes * 60000UL;
    scanOriginalTarget = pid_get_setpoint();
    scanOriginalMode = web_server_get_mode();
    scanTotalSteps = steps;
    scanCurrentStep = 0;
    resultCount = 0;
    scanAbort = false;
    scanRunning = true;
    scanDone = false;
    setPhase("starting");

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
        return false;
    }

    return true;
}

void ff_scan_stop(void) {
    if (scanRunning) {
        scanAbort = true;
    }
}

void ff_scan_get_status(FFScanStatus* status) {
    status->running = scanRunning;
    status->done = scanDone;
    status->currentStep = scanCurrentStep;
    status->totalSteps = scanTotalSteps;
    strncpy(status->phase, (const char*)scanPhase, sizeof(status->phase));
    status->phaseRemainingSec = scanPhaseRemaining;
}

uint8_t ff_scan_get_results(FFScanPoint* out, uint8_t maxCount) {
    uint8_t count = resultCount;
    if (count > maxCount) count = maxCount;
    memcpy(out, results, count * sizeof(FFScanPoint));
    return count;
}

void ff_scan_init(void) {
    resultCount = load_ff_curve(results, FF_SCAN_MAX_POINTS);
    if (resultCount > 0) {
        scanDone = true;
        sys_log(LOG_INFO, "FF scan: loaded %d points from storage", resultCount);
    }
}
