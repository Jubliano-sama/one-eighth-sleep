#include "temp_history.h"
#include "sys_log.h"
#include <SPIFFS.h>
#include <mutex>
#include <atomic>
static std::mutex historyLock;
static uint64_t historyWritten, ambientWritten;
#include <esp_partition.h>
#include "recording.h"

static const char* HISTORY_FILE = "/temp_history.bin";
static const char* AMBIENT_FILE = "/ambient_history.bin";
static const uint32_t HISTORY_MAGIC = 0x54485354;  // "THST"
static const uint32_t AMBIENT_MAGIC = 0x414D4254;  // "AMBT"
static std::atomic<bool> spiffsReady{false};
static std::mutex saveLock;
static bool legacyOffset;

bool temp_history_mount_failed() { return !spiffsReady; }
const char* temp_history_mount_error() {
    if (spiffsReady) return nullptr;
    return legacyOffset ? "Legacy recording partition at 0x3D0000. Back up flash before reinitializing storage." :
                          "Recording storage could not be mounted. Back up flash before reinitializing storage.";
}

bool temp_history_reinitialize() {
    std::lock_guard<std::mutex> guard(saveLock);
    if (spiffsReady || !SPIFFS.begin(true)) return false;
    recording_init(true);
    spiffsReady = true;
    return true;
}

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

TempHistoryCompact temp_history_pack(const TempHistoryEntry& e) {
    return {float_to_x10(e.temperature), float_to_x10(e.target), float_to_x10(e.ambient),
            e.peltierDuty, e.peltierMode, e.occupied};
}

// Helper: int16_t * 10 → float, INT16_MIN → NaN
static inline float x10_to_float(int16_t v) {
    if (v == INT16_MIN) return NAN;
    return v / 10.0f;
}

static bool write_exact(File& f, const void* data, size_t len) {
    return f.write((const uint8_t*)data, len) == len;
}

static size_t spiffs_free_bytes(void) {
    size_t total = SPIFFS.totalBytes();
    size_t used = SPIFFS.usedBytes();
    return total > used ? total - used : 0;
}

// A mount error on a populated partition must never erase the user's nights.
static bool recording_partition_is_blank() {
    const esp_partition_t* part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
    if (!part) return false;
    uint8_t bytes[512];
    for (size_t pos = 0; pos < part->size; pos += sizeof(bytes)) {
        size_t len = std::min(sizeof(bytes), size_t(part->size - pos));
        if (esp_partition_read(part, pos, bytes, len) != ESP_OK) return false;
        for (size_t i = 0; i < len; ++i) {
            if (bytes[i] == 0xff) continue;
            legacyOffset = part->address == 0x310000 && pos + i >= 0x3D0000 - 0x310000;
            return false;
        }
    }
    return true;
}

bool temp_history_init(void) {
    historyHead = 0;
    historyCount = 0;
    memset(history, 0, sizeof(history));
    ambientHistoryHead = 0;
    ambientHistoryCount = 0;
    memset(ambientHistory, 0, sizeof(ambientHistory));

    // Initialize SPIFFS and load saved history
    spiffsReady = SPIFFS.begin(false);
    if (!spiffsReady && recording_partition_is_blank()) spiffsReady = SPIFFS.begin(true);
    recording_init(spiffsReady);
    if (!spiffsReady) {
        sys_log(LOG_WARN, "SPIFFS mount failed, history won't persist");
    } else {
        size_t totalBytes = SPIFFS.totalBytes();
        size_t usedBytes = SPIFFS.usedBytes();
        sys_log(LOG_INFO, "SPIFFS: %u / %u bytes used (%u free)",
                usedBytes, totalBytes, totalBytes - usedBytes);
        temp_history_load();
    }

    sys_log(LOG_INFO, "Temp history: capacity %d entries (%d bytes), loaded %d",
            TEMP_HISTORY_SIZE, sizeof(history), historyCount);
    return spiffsReady;
}

void temp_history_add(float temperature, float target, uint8_t duty, uint8_t mode, uint8_t occupied, float ambient) {
    TempHistoryCompact sample = temp_history_pack({temperature, target, ambient, duty, mode, occupied});
    {
        std::lock_guard<std::mutex> guard(historyLock);
        ++historyWritten;
        history[historyHead] = sample;

        historyHead = (historyHead + 1) % TEMP_HISTORY_SIZE;

        if (historyCount < TEMP_HISTORY_SIZE) {
            historyCount++;
        }
    }
    recording_sample(sample);
}

size_t temp_history_get_count(void) {
    std::lock_guard<std::mutex> guard(historyLock);
    return historyCount;
}

static bool temp_history_get_entry_locked(size_t index, TempHistoryEntry* entry) {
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

bool temp_history_get_entry(size_t index, TempHistoryEntry* out) {
    std::lock_guard<std::mutex> guard(historyLock);
    return temp_history_get_entry_locked(index, out);
}

size_t temp_history_window(uint64_t& first) {
    std::lock_guard<std::mutex> guard(historyLock);
    first = historyWritten - historyCount;
    return historyCount;
}

bool temp_history_read(uint64_t sequence, TempHistoryEntry* out) {
    std::lock_guard<std::mutex> guard(historyLock);
    uint64_t first = historyWritten - historyCount;
    return sequence >= first && sequence < historyWritten && temp_history_get_entry_locked(sequence - first, out);
}

// Ambient temperature history implementation
void ambient_history_add(float temperature) {
    std::lock_guard<std::mutex> guard(historyLock);
    ++ambientWritten;
    ambientHistory[ambientHistoryHead] = temperature;
    ambientHistoryHead = (ambientHistoryHead + 1) % AMBIENT_HISTORY_SIZE;

    if (ambientHistoryCount < AMBIENT_HISTORY_SIZE) {
        ambientHistoryCount++;
    }
}

size_t ambient_history_get_count(void) {
    std::lock_guard<std::mutex> guard(historyLock);
    return ambientHistoryCount;
}

static bool ambient_history_get_entry_locked(size_t index, float* temperature) {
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

bool ambient_history_get_entry(size_t index, float* out) {
    std::lock_guard<std::mutex> guard(historyLock);
    return ambient_history_get_entry_locked(index, out);
}

size_t ambient_history_window(uint64_t& first) {
    std::lock_guard<std::mutex> guard(historyLock);
    first = ambientWritten - ambientHistoryCount;
    return ambientHistoryCount;
}

bool ambient_history_read(uint64_t sequence, float* out) {
    std::lock_guard<std::mutex> guard(historyLock);
    uint64_t first = ambientWritten - ambientHistoryCount;
    return sequence >= first && sequence < ambientWritten && ambient_history_get_entry_locked(sequence - first, out);
}

// --- Persistence to SPIFFS ---
// File format: [magic:4][count:4][entries:N*sizeof(TempHistoryCompact)]
// Linearized oldest-first on save.

template<class T, size_t N>
static void save_ring(const char* path, uint32_t magic, const T (&ring)[N], const size_t& head,
                      const size_t& count, const uint64_t& written) {
    uint32_t n;
    uint64_t first;
    size_t start;
    {
        std::lock_guard<std::mutex> guard(historyLock);
        n = count;
        first = written - n;
        start = (head + N - n) % N;
    }
    size_t size = 8 + n * sizeof(T);
    if (spiffs_free_bytes() < recording_reserve_bytes() + size) return;
    String tmp = String(path) + ".tmp", bak = String(path) + ".bak";
    // A previous rename failure may have left the good snapshot in the backup.
    if (SPIFFS.exists(bak)) {
        if (!SPIFFS.exists(path) && !SPIFFS.rename(bak, path)) return;
        if (SPIFFS.exists(bak) && !SPIFFS.remove(bak)) return;
    }
    File f = SPIFFS.open(tmp, "w");
    if (!f) return;
    bool ok = write_exact(f, &magic, 4) && write_exact(f, &n, 4);
    T chunk[48];
    for (size_t i = 0; ok && i < n;) {
        size_t pos = (start + i) % N;
        size_t len = std::min<size_t>(48, std::min<size_t>(n-i, N-pos));
        {
            std::lock_guard<std::mutex> guard(historyLock);
            if (first + i < written - count) { ok = false; break; }
            memcpy(chunk, ring + pos, len * sizeof(T));
        }
        ok = write_exact(f, chunk, len * sizeof(T));
        i += len;
    }
    f.flush();
    ok = ok && f.size() == size;
    f.close();
    if (ok && SPIFFS.exists(path)) ok = SPIFFS.rename(path, bak);
    if (ok) ok = SPIFFS.rename(tmp, path);
    if (!ok) {
        SPIFFS.remove(tmp);
        if (!SPIFFS.exists(path) && SPIFFS.exists(bak)) SPIFFS.rename(bak, path);
    } else if (SPIFFS.exists(bak)) SPIFFS.remove(bak);
}

void temp_history_save() {
    std::lock_guard<std::mutex> guard(saveLock);
    if (!spiffsReady) return;
    save_ring(HISTORY_FILE, HISTORY_MAGIC, history, historyHead, historyCount, historyWritten);
    save_ring(AMBIENT_FILE, AMBIENT_MAGIC, ambientHistory, ambientHistoryHead, ambientHistoryCount, ambientWritten);
}

void temp_history_load(void) {
    std::lock_guard<std::mutex> guard(historyLock);
    if (!spiffsReady) return;

    for (auto path : {HISTORY_FILE, AMBIENT_FILE}) {
        String backup = String(path) + ".bak";
        if (!SPIFFS.exists(path) && SPIFFS.exists(backup)) SPIFFS.rename(backup, path);
        if (SPIFFS.exists(String(path) + ".tmp")) SPIFFS.remove(String(path) + ".tmp");
    }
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

                cnt = f.read((uint8_t*)history, cnt * sizeof(history[0])) / sizeof(history[0]);
                historyCount = cnt;
                historyWritten += cnt;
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

                cnt = af.read((uint8_t*)ambientHistory, cnt * sizeof(ambientHistory[0])) / sizeof(ambientHistory[0]);
                ambientHistoryCount = cnt;
                ambientWritten += cnt;
                ambientHistoryHead = cnt % AMBIENT_HISTORY_SIZE;
                sys_log(LOG_INFO, "Loaded %d ambient history entries from flash", cnt);
            }
            af.close();
        }
    }
}
