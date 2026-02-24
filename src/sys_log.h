#ifndef SYS_LOG_H
#define SYS_LOG_H

#include <Arduino.h>

// Log levels
#define LOG_INFO  0
#define LOG_WARN  1
#define LOG_ERROR 2

// Log buffer configuration
#define LOG_BUFFER_SIZE   100
#define LOG_MSG_MAX_LEN   80

// Persistent log configuration (WARN + ERROR survive reboots)
#define PERSIST_LOG_MAX_ENTRIES 50   // Max entries kept on flash
#define PERSIST_LOG_MIN_LEVEL  LOG_WARN  // Minimum level to persist

typedef struct {
    uint32_t timestamp;  // millis()
    uint8_t  level;
    char     message[LOG_MSG_MAX_LEN];
} LogEntry;

void sys_log_init(void);
void sys_log(uint8_t level, const char* fmt, ...);
uint32_t sys_log_get_count(void);
// Write JSON array of log entries after 'afterIndex' into buffer. Returns next index for polling.
uint32_t sys_log_get_json(uint32_t afterIndex, String& out, uint16_t limit = 50);

// Load persistent logs from flash (call after SPIFFS is mounted)
void sys_log_load_persistent(void);

// Get persistent logs as JSON array string
void sys_log_get_persistent_json(String& out);

// Clear persistent log file
void sys_log_clear_persistent(void);

#endif
