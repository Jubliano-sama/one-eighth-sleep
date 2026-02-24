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

// Initialize temperature history (loads from flash if available)
void temp_history_init(void);

// Add a new entry (call periodically)
void temp_history_add(float temperature, float target, uint8_t duty, uint8_t mode, uint8_t occupied, float ambient);

// Save history to flash (call periodically to persist across reboots)
void temp_history_save(void);

// Load history from flash (called by init)
void temp_history_load(void);

// Get history data
size_t temp_history_get_count(void);
bool temp_history_get_entry(size_t index, TempHistoryEntry* entry);

// Ambient temperature history (lower frequency)
void ambient_history_add(float temperature);
size_t ambient_history_get_count(void);
bool ambient_history_get_entry(size_t index, float* temperature);

// --- Sleep session export ---

// Session file header
typedef struct __attribute__((packed)) {
    uint32_t magic;          // 0x534C4550 "SLEP"
    uint32_t startEpoch;     // Unix timestamp of session start (0 if NTP unavailable)
    uint32_t startMillis;    // millis() at session start
    uint32_t intervalMs;     // Interval between entries (TEMP_HISTORY_INTERVAL_MS * SESSION_DOWNSAMPLE)
    uint16_t entryCount;     // Number of entries stored
} SessionHeader;

// Mark current position as session start
void session_mark_start(void);

// Save session from marked start to current position into next available slot.
// Returns slot number (0-based) or -1 on failure.
int session_save(void);

// Get header for a saved session slot. Returns false if slot is empty.
bool session_get_header(uint8_t slot, SessionHeader* header);

// Get entry count for a slot (0 if empty)
uint16_t session_get_count(uint8_t slot);

// Read one entry from a saved session
bool session_get_entry(uint8_t slot, uint16_t index, TempHistoryEntry* entry);

// Delete a saved session slot
void session_delete(uint8_t slot);

#endif // TEMP_HISTORY_H
