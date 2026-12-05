#include "sys_log.h"
#include <SPIFFS.h>
#include <algorithm>
#include <esp_crc.h>
#include <mutex>
#include <stdarg.h>
#include <time.h>

namespace {
LogEntry live[LOG_BUFFER_SIZE];
uint32_t total = 0;
std::mutex liveLock, fileLock;

constexpr size_t capacity = PERSIST_LOG_MAX_ENTRIES;
constexpr char journalPath[] = "/events.bin";
constexpr char legacyPath[] = "/sys_log.bin";
bool mounted;
uint32_t bootId, newest;
const char* storageError;

// Each slot commits independently. A torn write cannot invalidate the other slots.
struct DiskEntry {
    uint32_t seq, boot, ms, epoch;
    char message[LOG_MSG_MAX_LEN];
    uint8_t level;
    uint8_t reserved[3];
    uint32_t checksum;
};
static_assert(sizeof(DiskEntry) == 104, "Persistent event format changed");
DiskEntry lastSaved{};

struct __attribute__((packed)) LegacyEntry {
    uint16_t boot;
    uint32_t ms;
    uint8_t level;
    char message[LOG_MSG_MAX_LEN];
};
struct LegacyHeader { uint32_t magic, count, head; };

size_t slotFor(uint32_t seq) { return (seq - 1) % capacity; }

uint32_t checksum(const DiskEntry& entry) {
    return esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&entry), offsetof(DiskEntry, checksum));
}

bool readEntry(File& file, size_t slot, DiskEntry& entry) {
    return file.seek(slot * sizeof(entry)) &&
           file.read(reinterpret_cast<uint8_t*>(&entry), sizeof(entry)) == sizeof(entry) &&
           entry.seq && slotFor(entry.seq) == slot && entry.level <= LOG_ERROR &&
           entry.message[sizeof(entry.message) - 1] == 0 && entry.checksum == checksum(entry);
}

void appendLocked(const LogEntry& source) {
    // A repeating fault still appears in the live log at full rate.
    if (source.level >= LOG_WARN && lastSaved.seq && lastSaved.level == source.level &&
        uint32_t(source.timestamp - lastSaved.ms) < 60000 &&
        strcmp(source.message, lastSaved.message) == 0) return;

    DiskEntry entry{};
    entry.seq = newest + 1;
    entry.boot = bootId;
    entry.ms = source.timestamp;
    time_t now = time(nullptr);
    if (now >= 1609459200) entry.epoch = uint32_t(now) - uint32_t(millis() - entry.ms) / 1000;
    entry.level = source.level;
    memcpy(entry.message, source.message, sizeof(entry.message));
    entry.checksum = checksum(entry);
    File file = SPIFFS.open(journalPath, SPIFFS.exists(journalPath) ? "r+" : "w+");
    size_t slot = slotFor(entry.seq);
    if (file && file.seek(slot * sizeof(entry)) &&
        file.write(reinterpret_cast<const uint8_t*>(&entry), sizeof(entry)) == sizeof(entry)) {
        file.flush();
        DiskEntry check;
        if (readEntry(file, slot, check) && check.seq == entry.seq && check.checksum == entry.checksum) {
            newest = entry.seq;
            lastSaved = entry;
            storageError = nullptr;
            return;
        }
    }
    storageError = "Could not write a persistent event";
}

void logMessage(uint8_t level, bool persist, const char* fmt, va_list args) {
    LogEntry entry{};
    entry.timestamp = millis();
    entry.level = level;
    vsnprintf(entry.message, sizeof(entry.message), fmt, args);
    Serial.printf("[%s] %s\n", level == LOG_ERROR ? "ERR" : level == LOG_WARN ? "WRN" : "INF", entry.message);
    {
        std::lock_guard<std::mutex> guard(liveLock);
        live[total % LOG_BUFFER_SIZE] = entry;
        ++total;
    }
    if (persist) {
        std::lock_guard<std::mutex> guard(fileLock);
        if (mounted) appendLocked(entry);
    }
}

void addRow(JsonObject row, uint32_t ms, uint8_t level, char* message) {
    row["t"] = ms;
    row["l"] = level;
    row["m"] = message;
}

const char* addLegacy(JsonArray rows, size_t limit) {
    if (!limit || !SPIFFS.exists(legacyPath)) return nullptr;
    File file = SPIFFS.open(legacyPath, "r");
    LegacyHeader header;
    if (!file || file.read(reinterpret_cast<uint8_t*>(&header), sizeof(header)) != sizeof(header) ||
        header.magic != 0x504C4F47 || header.count > capacity || header.head >= capacity)
        return "Could not read the older warning log";
    size_t count = std::min(limit, size_t(header.count));
    const char* error = nullptr;
    for (size_t i = 0; i < count; ++i) {
        size_t slot = (header.head + capacity - count + i) % capacity;
        LegacyEntry e;
        if (!file.seek(sizeof(header) + slot * sizeof(e)) ||
            file.read(reinterpret_cast<uint8_t*>(&e), sizeof(e)) != sizeof(e) ||
            e.level > LOG_ERROR || !memchr(e.message, 0, sizeof(e.message))) {
            error = "An incomplete older warning was skipped";
            continue;
        }
        auto row = rows.add<JsonObject>();
        addRow(row, e.ms, e.level, e.message);
        row["b"] = e.boot;
        row["legacy"] = true;
    }
    return error;
}
} // namespace

void sys_log(uint8_t level, const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    logMessage(level, level >= LOG_WARN, fmt, args);
    va_end(args);
}

void sys_log_event(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    logMessage(LOG_INFO, true, fmt, args);
    va_end(args);
}

uint32_t sys_log_get_json(uint32_t after, String& out, uint16_t limit) {
    JsonDocument doc;
    auto rows = doc["logs"].to<JsonArray>();
    uint32_t next;
    {
        std::lock_guard<std::mutex> guard(liveLock);
        uint32_t oldest = total > LOG_BUFFER_SIZE ? total - LOG_BUFFER_SIZE : 0;
        next = after < oldest || after > total ? oldest : after;
        for (uint16_t n = 0; next < total && n < limit; ++n, ++next) {
            auto& e = live[next % LOG_BUFFER_SIZE];
            addRow(rows.add<JsonObject>(), e.timestamp, e.level, e.message);
        }
    }
    doc["boot"] = bootId;
    doc["next"] = next;
    out = "";
    serializeJson(doc, out);
    return next;
}

void sys_log_load_persistent(bool ready, uint32_t boot) {
    // Called at startup before worker tasks or HTTP handlers are created.
    bootId = boot;
    if (!ready) { storageError = "Event storage could not be mounted"; return; }
    if (SPIFFS.exists(journalPath)) {
        File file = SPIFFS.open(journalPath, "r");
        if (!file) { storageError = "Event journal could not be opened"; return; }
        size_t slots = std::min(capacity, file.size() / sizeof(DiskEntry));
        for (size_t i = 0; i < slots; ++i) {
            DiskEntry e;
            if (readEntry(file, i, e) && e.seq > newest) newest = e.seq;
        }
    }
    mounted = true;
    uint32_t first = total > LOG_BUFFER_SIZE ? total - LOG_BUFFER_SIZE : 0;
    for (uint32_t i = first; i < total; ++i) {
        auto& e = live[i % LOG_BUFFER_SIZE];
        if (e.level >= LOG_WARN) appendLocked(e);
    }
}

const char* sys_log_get_persistent(JsonArray rows, bool includeAllLegacy) {
    std::lock_guard<std::mutex> guard(fileLock);
    if (!mounted) return storageError;
    size_t count = std::min(capacity, size_t(newest));
    // The report keeps the complete pre-upgrade archive available for investigation.
    const char* error = addLegacy(rows, includeAllLegacy ? capacity : capacity - count);
    if (!count) return storageError ? storageError : error;
    File file = SPIFFS.open(journalPath, "r");
    if (!file) return "Event journal could not be opened";
    for (size_t i = 0; i < count; ++i) {
        uint32_t seq = newest - count + 1 + i;
        DiskEntry e;
        if (!readEntry(file, slotFor(seq), e) || e.seq != seq) {
            error = "An incomplete event was skipped";
            continue;
        }
        auto row = rows.add<JsonObject>();
        addRow(row, e.ms, e.level, e.message);
        row["b"] = e.boot;
        if (e.epoch) row["epoch"] = e.epoch;
    }
    return storageError ? storageError : error;
}

bool sys_log_clear_persistent() {
    std::lock_guard<std::mutex> guard(fileLock);
    if (!mounted || (SPIFFS.exists(legacyPath) && !SPIFFS.remove(legacyPath)) ||
        (SPIFFS.exists(journalPath) && !SPIFFS.remove(journalPath))) return false;
    newest = 0;
    lastSaved = {};
    storageError = nullptr;
    return true;
}
