#include "temp_history.h"
#include "sys_log.h"

// Ring buffer for temperature history
static TempHistoryEntry history[TEMP_HISTORY_SIZE];
static size_t historyHead = 0;  // Next write position
static size_t historyCount = 0; // Number of entries

void temp_history_init(void) {
    historyHead = 0;
    historyCount = 0;
    memset(history, 0, sizeof(history));
    sys_log(LOG_INFO, "Temp history: capacity %d entries", TEMP_HISTORY_SIZE);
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
