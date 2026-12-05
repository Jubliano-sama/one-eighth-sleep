#ifndef TEMP_HISTORY_H
#define TEMP_HISTORY_H

#include <Arduino.h>
#include "config.h"

// Temperature history entry (public API - uses floats)
typedef struct {
    float temperature;
    float target;
    float ambient;        // Measured ambient temperature (NaN if no sensor)
    uint8_t peltierDuty;
    uint8_t peltierMode;  // 0=off, 1=heat, 2=cool
    uint8_t occupied;     // 1=in bed, 0=out of bed
} TempHistoryEntry;

// Compact storage entry (9 bytes vs 16 bytes, fits 12h in RAM)
typedef struct __attribute__((packed)) {
    int16_t temp_x10;     // temperature * 10, INT16_MIN = NaN
    int16_t target_x10;   // target * 10
    int16_t ambient_x10;  // ambient * 10, INT16_MIN = NaN
    uint8_t peltierDuty;
    uint8_t peltierMode;
    uint8_t occupied;
} TempHistoryCompact;

TempHistoryCompact temp_history_pack(const TempHistoryEntry& entry);

// Initialize temperature history (loads from flash if available)
bool temp_history_init(void);

// Add a new entry (call periodically)
void temp_history_add(float temperature, float target, uint8_t duty, uint8_t mode, uint8_t occupied, float ambient);

// Save history to flash (call periodically to persist across reboots)
bool temp_history_mount_failed();
const char* temp_history_mount_error();
bool temp_history_reinitialize();
void temp_history_save(void);

// Load history from flash (called by init)
void temp_history_load(void);

// Get history data
size_t temp_history_get_count(void);
size_t temp_history_window(uint64_t& first);
bool temp_history_read(uint64_t sequence, TempHistoryEntry* out);
bool temp_history_get_entry(size_t index, TempHistoryEntry* entry);

// Ambient temperature history (lower frequency)
void ambient_history_add(float temperature);
size_t ambient_history_get_count(void);
size_t ambient_history_window(uint64_t& first);
bool ambient_history_read(uint64_t sequence, float* out);
bool ambient_history_get_entry(size_t index, float* temperature);

#endif // TEMP_HISTORY_H
