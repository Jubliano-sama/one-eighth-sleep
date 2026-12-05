#pragma once

#include "temp_history.h"
#include <FS.h>
#include <memory>

// SLEP is the original fixed-interval format. SLP2 stores the actual time of each sample.
struct __attribute__((packed)) SessionHeader {
    uint32_t magic;
    uint32_t startEpoch;
    uint32_t startMillis;
    uint32_t intervalMs;
    uint16_t entryCount;
};

struct SessionReader {
    std::shared_ptr<uint8_t> slotLease;
    File file;
    uint32_t sessionEpoch = 0, sequence = 0;
    size_t dataOffset = sizeof(SessionHeader);
    SessionHeader header{};
    uint32_t durationSeconds = 0;
    bool partial = false;
    bool next(uint16_t index, TempHistoryCompact& sample, uint32_t& seconds);
};

void recording_init(bool mounted);
void recording_start(uint32_t epoch);
bool recording_set_start_epoch(uint32_t epoch);
void recording_resume(uint32_t epoch, uint32_t elapsedSeconds);
void recording_sample(const TempHistoryCompact& sample);
bool recording_finish();
const char* recording_error();
size_t recording_reserve_bytes();
bool session_open(uint8_t slot, SessionReader& reader);
uint32_t recording_revision();
bool session_delete(uint8_t slot);
