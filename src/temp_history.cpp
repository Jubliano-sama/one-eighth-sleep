#include "temp_history.h"
#include "sys_log.h"
#include <SPIFFS.h>

static const char* HISTORY_FILE = "/temp_history.bin";
static const char* AMBIENT_FILE = "/ambient_history.bin";
static const uint32_t HISTORY_MAGIC = 0x54485354;  // "THST"
static const uint32_t AMBIENT_MAGIC = 0x414D4254;  // "AMBT"
static bool spiffsReady = false;

// Compact ring buffer for temperature history (9 bytes/entry instead of 16)
static TempHistoryCompact history[TEMP_HISTORY_SIZE];
static size_t historyHead = 0;  // Next write position
static size_t historyCount = 0; // Number of entries

// Ring buffer for ambient temperature history (lower frequency)
static float ambientHistory[AMBIENT_HISTORY_SIZE];
static size_t ambientHistoryHead = 0;
static size_t ambientHistoryCount = 0;

// Helper: float to int16_t * 10, NaN → INT16_MIN
static inline int16_t float_to_x10(float v) {
    if (isnan(v)) return INT16_MIN;
    return (int16_t)(v * 10.0f + (v >= 0 ? 0.5f : -0.5f));
}

// Helper: int16_t * 10 → float, INT16_MIN → NaN
static inline float x10_to_float(int16_t v) {
    if (v == INT16_MIN) return NAN;
    return v / 10.0f;
}

void temp_history_init(void) {
    historyHead = 0;
    historyCount = 0;
    memset(history, 0, sizeof(history));
    ambientHistoryHead = 0;
    ambientHistoryCount = 0;
    memset(ambientHistory, 0, sizeof(ambientHistory));

    // Initialize SPIFFS and load saved history
    if (!SPIFFS.begin(true)) {
        sys_log(LOG_WARN, "SPIFFS mount failed, history won't persist");
    } else {
        spiffsReady = true;
        temp_history_load();
    }

    sys_log(LOG_INFO, "Temp history: capacity %d entries (%d bytes), loaded %d",
            TEMP_HISTORY_SIZE, sizeof(history), historyCount);
}

void temp_history_add(float temperature, float target, uint8_t duty, uint8_t mode, uint8_t occupied, float ambient) {
    TempHistoryCompact* e = &history[historyHead];
    e->temp_x10 = float_to_x10(temperature);
    e->target_x10 = float_to_x10(target);
    e->ambient_x10 = float_to_x10(ambient);
    e->peltierDuty = duty;
    e->peltierMode = mode;
    e->occupied = occupied;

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
    size_t pos;
    if (historyCount < TEMP_HISTORY_SIZE) {
        pos = index;
    } else {
        pos = (historyHead + index) % TEMP_HISTORY_SIZE;
    }

    const TempHistoryCompact* c = &history[pos];
    entry->temperature = x10_to_float(c->temp_x10);
    entry->target = x10_to_float(c->target_x10);
    entry->ambient = x10_to_float(c->ambient_x10);
    entry->peltierDuty = c->peltierDuty;
    entry->peltierMode = c->peltierMode;
    entry->occupied = c->occupied;
    return true;
}

// Ambient temperature history implementation
void ambient_history_add(float temperature) {
    ambientHistory[ambientHistoryHead] = temperature;
    ambientHistoryHead = (ambientHistoryHead + 1) % AMBIENT_HISTORY_SIZE;

    if (ambientHistoryCount < AMBIENT_HISTORY_SIZE) {
        ambientHistoryCount++;
    }
}

size_t ambient_history_get_count(void) {
    return ambientHistoryCount;
}

bool ambient_history_get_entry(size_t index, float* temperature) {
    if (index >= ambientHistoryCount) {
        return false;
    }

    size_t pos;
    if (ambientHistoryCount < AMBIENT_HISTORY_SIZE) {
        pos = index;
    } else {
        pos = (ambientHistoryHead + index) % AMBIENT_HISTORY_SIZE;
    }

    *temperature = ambientHistory[pos];
    return true;
}

// --- Persistence to SPIFFS ---
// File format: [magic:4][count:4][entries:N*sizeof(TempHistoryCompact)]
// Linearized oldest-first on save.

void temp_history_save(void) {
    if (!spiffsReady) return;

    // Save main history
    File f = SPIFFS.open(HISTORY_FILE, "w");
    if (!f) {
        sys_log(LOG_WARN, "Failed to open history file for writing");
        return;
    }

    f.write((uint8_t*)&HISTORY_MAGIC, 4);
    uint32_t cnt = (uint32_t)historyCount;
    f.write((uint8_t*)&cnt, 4);

    // Write entries in chronological order (oldest first)
    for (size_t i = 0; i < historyCount; i++) {
        size_t pos;
        if (historyCount < TEMP_HISTORY_SIZE) {
            pos = i;
        } else {
            pos = (historyHead + i) % TEMP_HISTORY_SIZE;
        }
        f.write((uint8_t*)&history[pos], sizeof(TempHistoryCompact));
    }
    f.close();

    // Save ambient history
    File af = SPIFFS.open(AMBIENT_FILE, "w");
    if (!af) {
        sys_log(LOG_WARN, "Failed to open ambient history file for writing");
        return;
    }

    af.write((uint8_t*)&AMBIENT_MAGIC, 4);
    uint32_t acnt = (uint32_t)ambientHistoryCount;
    af.write((uint8_t*)&acnt, 4);

    for (size_t i = 0; i < ambientHistoryCount; i++) {
        size_t pos;
        if (ambientHistoryCount < AMBIENT_HISTORY_SIZE) {
            pos = i;
        } else {
            pos = (ambientHistoryHead + i) % AMBIENT_HISTORY_SIZE;
        }
        af.write((uint8_t*)&ambientHistory[pos], sizeof(float));
    }
    af.close();

    sys_log(LOG_INFO, "History saved: %d temp, %d ambient entries", historyCount, ambientHistoryCount);
}

void temp_history_load(void) {
    if (!spiffsReady) return;

    // Load main history
    if (SPIFFS.exists(HISTORY_FILE)) {
        File f = SPIFFS.open(HISTORY_FILE, "r");
        if (f) {
            uint32_t magic = 0;
            f.read((uint8_t*)&magic, 4);
            if (magic == HISTORY_MAGIC) {
                uint32_t cnt = 0;
                f.read((uint8_t*)&cnt, 4);
                if (cnt > TEMP_HISTORY_SIZE) cnt = TEMP_HISTORY_SIZE;

                for (size_t i = 0; i < cnt; i++) {
                    if (f.read((uint8_t*)&history[i], sizeof(TempHistoryCompact)) != sizeof(TempHistoryCompact)) {
                        cnt = i;
                        break;
                    }
                }
                historyCount = cnt;
                historyHead = cnt % TEMP_HISTORY_SIZE;
                sys_log(LOG_INFO, "Loaded %d temp history entries from flash", cnt);
            } else {
                sys_log(LOG_WARN, "History file bad magic, ignoring");
            }
            f.close();
        }
    }

    // Load ambient history
    if (SPIFFS.exists(AMBIENT_FILE)) {
        File af = SPIFFS.open(AMBIENT_FILE, "r");
        if (af) {
            uint32_t magic = 0;
            af.read((uint8_t*)&magic, 4);
            if (magic == AMBIENT_MAGIC) {
                uint32_t cnt = 0;
                af.read((uint8_t*)&cnt, 4);
                if (cnt > AMBIENT_HISTORY_SIZE) cnt = AMBIENT_HISTORY_SIZE;

                for (size_t i = 0; i < cnt; i++) {
                    if (af.read((uint8_t*)&ambientHistory[i], sizeof(float)) != sizeof(float)) {
                        cnt = i;
                        break;
                    }
                }
                ambientHistoryCount = cnt;
                ambientHistoryHead = cnt % AMBIENT_HISTORY_SIZE;
                sys_log(LOG_INFO, "Loaded %d ambient history entries from flash", cnt);
            }
            af.close();
        }
    }
}

// --- Sleep session export ---

static const uint32_t SESSION_MAGIC = 0x534C4550;  // "SLEP"
static size_t sessionStartCount = 0;  // historyCount at session start
static uint32_t sessionStartMillis = 0;
static uint32_t sessionStartEpoch = 0;

static String session_filename(uint8_t slot) {
    return "/session_" + String(slot) + ".bin";
}

void session_mark_start(void) {
    sessionStartCount = historyCount;
    sessionStartMillis = millis();
    // Get NTP epoch if available
    time_t now;
    time(&now);
    sessionStartEpoch = (now > 1700000000) ? (uint32_t)now : 0;  // Sanity check for valid NTP
    sys_log(LOG_INFO, "Session recording started (epoch=%u)", sessionStartEpoch);
}

// Find the oldest slot (by epoch) or first empty slot
static int find_next_slot(void) {
    uint32_t oldestEpoch = UINT32_MAX;
    int oldestSlot = 0;
    bool foundEmpty = false;

    for (uint8_t i = 0; i < SESSION_SLOT_COUNT; i++) {
        String fn = session_filename(i);
        if (!SPIFFS.exists(fn)) {
            if (!foundEmpty) {
                oldestSlot = i;
                foundEmpty = true;
            }
            continue;
        }
        if (foundEmpty) continue;  // Prefer empty slots

        File f = SPIFFS.open(fn, "r");
        if (!f) continue;
        SessionHeader hdr;
        if (f.read((uint8_t*)&hdr, sizeof(hdr)) == sizeof(hdr) && hdr.magic == SESSION_MAGIC) {
            if (hdr.startEpoch < oldestEpoch) {
                oldestEpoch = hdr.startEpoch;
                oldestSlot = i;
            }
        }
        f.close();
    }

    return oldestSlot;
}

int session_save(void) {
    if (!spiffsReady) return -1;

    // Calculate how many entries were recorded since session start
    size_t totalEntries;
    if (historyCount >= sessionStartCount) {
        totalEntries = historyCount - sessionStartCount;
    } else {
        // Counter wrapped (unlikely but handle it)
        totalEntries = historyCount;
    }

    if (totalEntries == 0) {
        sys_log(LOG_WARN, "Session save: no entries recorded");
        return -1;
    }

    // Cap to what's still in the ring buffer
    if (totalEntries > TEMP_HISTORY_SIZE) {
        totalEntries = TEMP_HISTORY_SIZE;
    }

    // Downsample: take every SESSION_DOWNSAMPLE-th entry
    uint16_t saveCount = 0;
    size_t startIdx = historyCount - totalEntries;  // Logical start index

    // Count entries to save
    for (size_t i = 0; i < totalEntries; i += SESSION_DOWNSAMPLE) {
        saveCount++;
        if (saveCount >= SESSION_MAX_ENTRIES) break;
    }

    int slot = find_next_slot();
    String fn = session_filename(slot);

    File f = SPIFFS.open(fn, "w");
    if (!f) {
        sys_log(LOG_WARN, "Session save: failed to open %s", fn.c_str());
        return -1;
    }

    // Write header
    SessionHeader hdr;
    hdr.magic = SESSION_MAGIC;
    hdr.startEpoch = sessionStartEpoch;
    hdr.startMillis = sessionStartMillis;
    hdr.intervalMs = TEMP_HISTORY_INTERVAL_MS * SESSION_DOWNSAMPLE;
    hdr.entryCount = saveCount;
    f.write((uint8_t*)&hdr, sizeof(hdr));

    // Write downsampled entries from the ring buffer
    uint16_t written = 0;
    for (size_t i = 0; i < totalEntries && written < saveCount; i += SESSION_DOWNSAMPLE) {
        // Map logical index to ring buffer position
        size_t logicalIdx = startIdx + i;
        size_t bufPos;
        if (historyCount < TEMP_HISTORY_SIZE) {
            bufPos = logicalIdx;
        } else {
            bufPos = (historyHead + (logicalIdx - (historyCount - TEMP_HISTORY_SIZE))) % TEMP_HISTORY_SIZE;
        }
        f.write((uint8_t*)&history[bufPos], sizeof(TempHistoryCompact));
        written++;
    }

    f.close();
    sys_log(LOG_INFO, "Session saved to slot %d: %d entries (%.1f hours)",
            slot, written, (float)written * hdr.intervalMs / 3600000.0f);
    return slot;
}

bool session_get_header(uint8_t slot, SessionHeader* header) {
    if (slot >= SESSION_SLOT_COUNT || !spiffsReady) return false;

    String fn = session_filename(slot);
    if (!SPIFFS.exists(fn)) return false;

    File f = SPIFFS.open(fn, "r");
    if (!f) return false;

    bool ok = (f.read((uint8_t*)header, sizeof(SessionHeader)) == sizeof(SessionHeader)
               && header->magic == SESSION_MAGIC);
    f.close();
    return ok;
}

uint16_t session_get_count(uint8_t slot) {
    SessionHeader hdr;
    if (!session_get_header(slot, &hdr)) return 0;
    return hdr.entryCount;
}

bool session_get_entry(uint8_t slot, uint16_t index, TempHistoryEntry* entry) {
    if (slot >= SESSION_SLOT_COUNT || !spiffsReady) return false;

    String fn = session_filename(slot);
    File f = SPIFFS.open(fn, "r");
    if (!f) return false;

    SessionHeader hdr;
    if (f.read((uint8_t*)&hdr, sizeof(hdr)) != sizeof(hdr) || hdr.magic != SESSION_MAGIC) {
        f.close();
        return false;
    }

    if (index >= hdr.entryCount) {
        f.close();
        return false;
    }

    f.seek(sizeof(SessionHeader) + index * sizeof(TempHistoryCompact));
    TempHistoryCompact c;
    if (f.read((uint8_t*)&c, sizeof(c)) != sizeof(c)) {
        f.close();
        return false;
    }
    f.close();

    entry->temperature = (c.temp_x10 == INT16_MIN) ? NAN : c.temp_x10 / 10.0f;
    entry->target = (c.target_x10 == INT16_MIN) ? NAN : c.target_x10 / 10.0f;
    entry->ambient = (c.ambient_x10 == INT16_MIN) ? NAN : c.ambient_x10 / 10.0f;
    entry->peltierDuty = c.peltierDuty;
    entry->peltierMode = c.peltierMode;
    entry->occupied = c.occupied;
    return true;
}

void session_delete(uint8_t slot) {
    if (slot >= SESSION_SLOT_COUNT || !spiffsReady) return;
    String fn = session_filename(slot);
    if (SPIFFS.exists(fn)) {
        SPIFFS.remove(fn);
        sys_log(LOG_INFO, "Session slot %d deleted", slot);
    }
}
