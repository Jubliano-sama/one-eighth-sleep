#include "sys_log.h"
#include <stdarg.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <SPIFFS.h>

static LogEntry logBuffer[LOG_BUFFER_SIZE];
static uint32_t logHead = 0;      // Next write position in ring buffer
static uint32_t logTotalCount = 0; // Total entries ever written (monotonic)
static SemaphoreHandle_t logMutex = NULL;

// Persistent log ring buffer (WARN/ERROR only, survives reboots)
static const char* PERSIST_LOG_FILE = "/sys_log.bin";
static const uint32_t PERSIST_MAGIC = 0x504C4F47;  // "PLOG"

// Header: [magic:4][count:4][head:4]
// Entries: [boot_id:2][timestamp:4][level:1][msg:LOG_MSG_MAX_LEN]
typedef struct __attribute__((packed)) {
    uint16_t bootId;
    uint32_t timestamp;
    uint8_t  level;
    char     message[LOG_MSG_MAX_LEN];
} PersistLogEntry;

static uint16_t currentBootId = 0;
static bool persistReady = false;

// Forward declarations
static void persist_append(uint8_t level, const char* msg);

void sys_log_init(void) {
    logMutex = xSemaphoreCreateMutex();
    memset(logBuffer, 0, sizeof(logBuffer));
}

void sys_log(uint8_t level, const char* fmt, ...) {
    char buf[LOG_MSG_MAX_LEN];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    // Always print to serial
    const char* levelStr = level == LOG_ERROR ? "ERR" : (level == LOG_WARN ? "WRN" : "INF");
    Serial.printf("[%s] %s\n", levelStr, buf);

    // Write to ring buffer
    if (logMutex && xSemaphoreTake(logMutex, pdMS_TO_TICKS(50))) {
        LogEntry& entry = logBuffer[logHead % LOG_BUFFER_SIZE];
        entry.timestamp = millis();
        entry.level = level;
        strncpy(entry.message, buf, LOG_MSG_MAX_LEN - 1);
        entry.message[LOG_MSG_MAX_LEN - 1] = '\0';
        logHead = (logHead + 1) % LOG_BUFFER_SIZE;
        logTotalCount++;
        xSemaphoreGive(logMutex);
    }

    // Persist WARN and ERROR to flash
    if (persistReady && level >= PERSIST_LOG_MIN_LEVEL) {
        persist_append(level, buf);
    }
}

uint32_t sys_log_get_count(void) {
    return logTotalCount;
}

uint32_t sys_log_get_json(uint32_t afterIndex, String& out, uint16_t limit) {
    out = "{\"logs\":[";

    if (!logMutex || !xSemaphoreTake(logMutex, pdMS_TO_TICKS(100))) {
        out += "],\"next\":0}";
        return 0;
    }

    uint32_t totalCount = logTotalCount;
    uint32_t available = LOG_BUFFER_SIZE < totalCount ? LOG_BUFFER_SIZE : totalCount;

    // Calculate the oldest available index
    uint32_t oldestIndex = totalCount > LOG_BUFFER_SIZE ? totalCount - LOG_BUFFER_SIZE : 0;

    // If afterIndex is before oldest available, start from oldest
    uint32_t startIndex = afterIndex > oldestIndex ? afterIndex : oldestIndex;

    uint16_t written = 0;
    for (uint32_t i = startIndex; i < totalCount && written < limit; i++) {
        uint32_t bufIdx = i % LOG_BUFFER_SIZE;
        const LogEntry& entry = logBuffer[bufIdx];

        if (written > 0) out += ',';
        out += "{\"t\":";
        out += String(entry.timestamp);
        out += ",\"l\":";
        out += String(entry.level);
        out += ",\"m\":\"";
        // Escape quotes and backslashes in message
        for (const char* p = entry.message; *p; p++) {
            if (*p == '"') out += "\\\"";
            else if (*p == '\\') out += "\\\\";
            else if (*p == '\n') out += "\\n";
            else out += *p;
        }
        out += "\"}";
        written++;
    }

    xSemaphoreGive(logMutex);

    out += "],\"next\":";
    out += String(totalCount);
    out += '}';

    return totalCount;
}

// --- Persistent log implementation ---

// Read header from file, returns true if valid
static bool persist_read_header(File& f, uint32_t& count, uint32_t& head) {
    uint32_t magic = 0;
    if (f.read((uint8_t*)&magic, 4) != 4 || magic != PERSIST_MAGIC) return false;
    if (f.read((uint8_t*)&count, 4) != 4) return false;
    if (f.read((uint8_t*)&head, 4) != 4) return false;
    return count <= PERSIST_LOG_MAX_ENTRIES && head < PERSIST_LOG_MAX_ENTRIES;
}

static void persist_append(uint8_t level, const char* msg) {
    uint32_t count = 0, head = 0;
    const size_t headerSize = 12;  // magic + count + head
    const size_t entrySize = sizeof(PersistLogEntry);
    const size_t fileSize = headerSize + PERSIST_LOG_MAX_ENTRIES * entrySize;

    // Open for read+write if exists, otherwise create
    bool fileExists = SPIFFS.exists(PERSIST_LOG_FILE);
    File f = SPIFFS.open(PERSIST_LOG_FILE, fileExists ? "r+" : "w");
    if (!f) return;

    if (fileExists) {
        if (!persist_read_header(f, count, head)) {
            // Corrupted, recreate
            f.close();
            f = SPIFFS.open(PERSIST_LOG_FILE, "w");
            if (!f) return;
            count = 0;
            head = 0;
        }
    }

    // If new file or recreated, write full file with zeroed entries
    if (!fileExists || f.size() < fileSize) {
        f.close();
        f = SPIFFS.open(PERSIST_LOG_FILE, "w");
        if (!f) return;
        // Write header
        f.write((uint8_t*)&PERSIST_MAGIC, 4);
        f.write((uint8_t*)&count, 4);
        f.write((uint8_t*)&head, 4);
        // Write zeroed entries
        PersistLogEntry empty;
        memset(&empty, 0, sizeof(empty));
        for (uint32_t i = 0; i < PERSIST_LOG_MAX_ENTRIES; i++) {
            f.write((uint8_t*)&empty, entrySize);
        }
        f.close();
        f = SPIFFS.open(PERSIST_LOG_FILE, "r+");
        if (!f) return;
    }

    // Build entry
    PersistLogEntry entry;
    entry.bootId = currentBootId;
    entry.timestamp = millis();
    entry.level = level;
    strncpy(entry.message, msg, LOG_MSG_MAX_LEN - 1);
    entry.message[LOG_MSG_MAX_LEN - 1] = '\0';

    // Write entry at head position
    f.seek(headerSize + head * entrySize);
    f.write((uint8_t*)&entry, entrySize);

    // Update header
    head = (head + 1) % PERSIST_LOG_MAX_ENTRIES;
    if (count < PERSIST_LOG_MAX_ENTRIES) count++;
    f.seek(0);
    f.write((uint8_t*)&PERSIST_MAGIC, 4);
    f.write((uint8_t*)&count, 4);
    f.write((uint8_t*)&head, 4);

    f.close();
}

void sys_log_load_persistent(void) {
    // Assign a new boot ID based on the highest seen + 1
    if (SPIFFS.exists(PERSIST_LOG_FILE)) {
        File f = SPIFFS.open(PERSIST_LOG_FILE, "r");
        if (f) {
            uint32_t count = 0, head = 0;
            if (persist_read_header(f, count, head)) {
                uint16_t maxBoot = 0;
                PersistLogEntry entry;
                for (uint32_t i = 0; i < count; i++) {
                    size_t pos;
                    if (count < PERSIST_LOG_MAX_ENTRIES) {
                        pos = i;
                    } else {
                        pos = (head + i) % PERSIST_LOG_MAX_ENTRIES;
                    }
                    f.seek(12 + pos * sizeof(PersistLogEntry));
                    if (f.read((uint8_t*)&entry, sizeof(entry)) == sizeof(entry)) {
                        if (entry.bootId > maxBoot) maxBoot = entry.bootId;
                    }
                }
                currentBootId = maxBoot + 1;
                Serial.printf("[INF] Persistent log: %d entries from %d boots, new boot #%d\n",
                              count, maxBoot + 1, currentBootId);
            }
            f.close();
        }
    }
    persistReady = true;
}

void sys_log_get_persistent_json(String& out) {
    out = "[";

    if (!SPIFFS.exists(PERSIST_LOG_FILE)) {
        out += "]";
        return;
    }

    File f = SPIFFS.open(PERSIST_LOG_FILE, "r");
    if (!f) {
        out += "]";
        return;
    }

    uint32_t count = 0, head = 0;
    if (!persist_read_header(f, count, head)) {
        f.close();
        out += "]";
        return;
    }

    PersistLogEntry entry;
    bool first = true;
    for (uint32_t i = 0; i < count; i++) {
        size_t pos;
        if (count < PERSIST_LOG_MAX_ENTRIES) {
            pos = i;
        } else {
            pos = (head + i) % PERSIST_LOG_MAX_ENTRIES;
        }
        f.seek(12 + pos * sizeof(PersistLogEntry));
        if (f.read((uint8_t*)&entry, sizeof(entry)) != sizeof(entry)) break;

        if (!first) out += ',';
        first = false;
        out += "{\"b\":";
        out += String(entry.bootId);
        out += ",\"t\":";
        out += String(entry.timestamp);
        out += ",\"l\":";
        out += String(entry.level);
        out += ",\"m\":\"";
        for (const char* p = entry.message; *p; p++) {
            if (*p == '"') out += "\\\"";
            else if (*p == '\\') out += "\\\\";
            else if (*p == '\n') out += "\\n";
            else out += *p;
        }
        out += "\"}";
    }

    f.close();
    out += "]";
}

void sys_log_clear_persistent(void) {
    if (SPIFFS.exists(PERSIST_LOG_FILE)) {
        SPIFFS.remove(PERSIST_LOG_FILE);
    }
}
