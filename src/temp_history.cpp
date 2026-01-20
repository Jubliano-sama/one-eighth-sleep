#include "temp_history.h"

// Ring buffer for temperature history
static TempHistoryEntry history[TEMP_HISTORY_SIZE];
static size_t historyHead = 0;  // Next write position
static size_t historyCount = 0; // Number of entries

void temp_history_init(void) {
    historyHead = 0;
    historyCount = 0;
    memset(history, 0, sizeof(history));
    Serial.printf("[TempHistory] Initialized, capacity: %d entries\n", TEMP_HISTORY_SIZE);
}

void temp_history_add(float temperature, float target, uint8_t duty, uint8_t mode) {
    history[historyHead].temperature = temperature;
    history[historyHead].target = target;
    history[historyHead].peltierDuty = duty;
    history[historyHead].peltierMode = mode;

    historyHead = (historyHead + 1) % TEMP_HISTORY_SIZE;

    if (historyCount < TEMP_HISTORY_SIZE) {
        historyCount++;
    }
}

size_t temp_history_get_count(void) {
    return historyCount;
}

bool temp_history_get_entry(size_t index, TempHistoryEntry* entry) {
    if (index >= historyCount) {
        return false;
    }

    // Calculate actual position in ring buffer
    // Oldest entry is at (historyHead - historyCount) wrapped
    size_t pos;
    if (historyCount < TEMP_HISTORY_SIZE) {
        pos = index;
    } else {
        pos = (historyHead + index) % TEMP_HISTORY_SIZE;
    }

    *entry = history[pos];
    return true;
}

size_t temp_history_get_all(TempHistoryEntry* entries, size_t maxCount) {
    size_t count = (historyCount < maxCount) ? historyCount : maxCount;

    for (size_t i = 0; i < count; i++) {
        temp_history_get_entry(i, &entries[i]);
    }

    return count;
}

void temp_history_get_range(float* minTemp, float* maxTemp) {
    if (historyCount == 0) {
        *minTemp = 0;
        *maxTemp = 0;
        return;
    }

    float minT = 1000.0f;
    float maxT = -1000.0f;
    bool foundValid = false;

    for (size_t i = 0; i < historyCount; i++) {
        TempHistoryEntry entry;
        if (temp_history_get_entry(i, &entry)) {
            if (!isnan(entry.temperature)) {
                if (entry.temperature < minT) minT = entry.temperature;
                if (entry.temperature > maxT) maxT = entry.temperature;
                foundValid = true;
            }
        }
    }

    // Return sensible defaults if no valid temperatures found
    if (!foundValid) {
        *minTemp = 0;
        *maxTemp = 0;
    } else {
        *minTemp = minT;
        *maxTemp = maxT;
    }
}

void temp_history_clear(void) {
    historyHead = 0;
    historyCount = 0;
    Serial.println("[TempHistory] Cleared");
}
