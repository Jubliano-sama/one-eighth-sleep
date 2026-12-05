#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>

#define LOG_INFO  0
#define LOG_WARN  1
#define LOG_ERROR 2

#define LOG_BUFFER_SIZE 100
#define LOG_MSG_MAX_LEN 80
#define PERSIST_LOG_MAX_ENTRIES 50

struct LogEntry {
    uint32_t timestamp;
    uint8_t level;
    char message[LOG_MSG_MAX_LEN];
};

void sys_log(uint8_t level, const char* fmt, ...);
// Persist a session or firmware lifecycle event in addition to warnings and errors.
void sys_log_event(const char* fmt, ...);
uint32_t sys_log_get_json(uint32_t afterIndex, String& out, uint16_t limit = 50);
void sys_log_load_persistent(bool mounted, uint32_t boot);
const char* sys_log_get_persistent(JsonArray rows, bool includeAllLegacy = false);
bool sys_log_clear_persistent();
