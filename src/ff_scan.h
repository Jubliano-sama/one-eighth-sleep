#ifndef FF_SCAN_H
#define FF_SCAN_H

#include <Arduino.h>
#include "config.h"

typedef struct {
    float target;
    float avgPower;    // Signed power % (-100 to +100)
    float avgAmbient;
    float avgTemp;
    float ff;          // %/°C (NaN if tempDiff too small)
    uint8_t samples;
} FFScanPoint;

typedef struct {
    bool running;
    bool done;         // true after scan completes (results available)
    uint8_t currentStep;
    uint8_t totalSteps;
    char phase[12];    // "idle", "settling", "measuring", "done"
    uint32_t phaseRemainingSec;
} FFScanStatus;

// Start a scan. Returns false if already running or invalid params.
bool ff_scan_start(float fromTemp, float toTemp, float stepTemp,
                   uint32_t settleMinutes, uint32_t measureMinutes);

// Stop a running scan (restores original target)
void ff_scan_stop(void);

// Get current scan status
void ff_scan_get_status(FFScanStatus* status);

// Get results (returns count, up to FF_SCAN_MAX_POINTS)
uint8_t ff_scan_get_results(FFScanPoint* out, uint8_t maxCount);

// Load saved curve from storage (call at startup)
void ff_scan_init(void);

#endif // FF_SCAN_H
