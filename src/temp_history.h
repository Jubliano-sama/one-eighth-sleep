#ifndef TEMP_HISTORY_H
#define TEMP_HISTORY_H

#include <Arduino.h>
#include "config.h"

// Temperature history entry
typedef struct {
    float temperature;
    float target;
    uint8_t peltierDuty;
    uint8_t peltierMode;  // 0=off, 1=heat, 2=cool
} TempHistoryEntry;

// Initialize temperature history
void temp_history_init(void);

// Add a new entry (call periodically)
void temp_history_add(float temperature, float target, uint8_t duty, uint8_t mode);

// Get history data
size_t temp_history_get_count(void);
bool temp_history_get_entry(size_t index, TempHistoryEntry* entry);

#endif // TEMP_HISTORY_H
