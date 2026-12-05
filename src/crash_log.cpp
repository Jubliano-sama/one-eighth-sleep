#include "crash_log.h"
#include <Arduino.h>
#include <Preferences.h>
#include <esp_attr.h>
#include <esp_core_dump.h>
#include <esp_crc.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <mutex>
#include <time.h>

namespace {
constexpr size_t bootCount = 8;
constexpr uint32_t recordVersion = 1;

struct Observation {
    uint32_t boot;
    uint32_t uptimeSeconds;
    uint32_t epoch;
    uint32_t freeHeap;
    uint32_t minHeap;
    uint32_t sessionOn;
};
struct RetainedObservation {
    Observation sample;
    uint32_t checksum;
};
// RTC memory can survive a watchdog or software reset. Power loss can erase it.
RTC_NOINIT_ATTR RetainedObservation retained;

struct BootRecord {
    uint32_t version;
    uint32_t number;
    uint32_t reason;
    uint32_t startEpoch;
    char firmware[65];
    Observation previous;
};
BootRecord boots[bootCount]{};
uint32_t currentBoot;
Preferences prefs;
std::mutex bootLock;
bool prefsOpen, bootSaved;

void keyFor(size_t slot, char (&key)[8]) {
    snprintf(key, sizeof(key), "boot%u", unsigned(slot));
}

BootRecord& current() {
    return boots[(currentBoot - 1) % bootCount];
}

void saveCurrent() {
    char key[8];
    keyFor((currentBoot - 1) % bootCount, key);
    bootSaved = prefsOpen && prefs.putBytes(key, &current(), sizeof(BootRecord)) == sizeof(BootRecord);
}

uint32_t checksum(const Observation& sample) {
    return esp_crc32_le(0, reinterpret_cast<const uint8_t*>(&sample), sizeof(sample));
}

const char* reasonName(uint32_t reason) {
    switch (reason) {
        case ESP_RST_POWERON:   return "Power-on";
        case ESP_RST_EXT:       return "External reset";
        case ESP_RST_SW:        return "Software restart";
        case ESP_RST_PANIC:     return "Panic";
        case ESP_RST_INT_WDT:   return "Interrupt watchdog";
        case ESP_RST_TASK_WDT:  return "Task watchdog";
        case ESP_RST_WDT:       return "Watchdog";
        case ESP_RST_DEEPSLEEP: return "Deep sleep wakeup";
        case ESP_RST_BROWNOUT:  return "Brownout";
        case ESP_RST_SDIO:      return "SDIO reset";
        default:                return "Unknown";
    }
}

void addPanicSummary(JsonDocument& report) {
    // The SDK stores the last panic separately from the application and SPIFFS.
    // A later power cycle or OTA need not have caused that saved panic.
    const auto* part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, nullptr);
    report["lastPanic"] = nullptr;
    if (!part) {
        report["panicStorageError"] = "No core dump partition";
        return;
    }
    uint32_t size = 0;
    esp_err_t result = esp_partition_read(part, 0, &size, sizeof(size));
    if (result == ESP_OK && (size == 0 || size == UINT32_MAX)) return;
    esp_core_dump_summary_t summary{};
    if (result == ESP_OK) result = esp_core_dump_image_check();
    if (result == ESP_OK) result = esp_core_dump_get_summary(&summary);
    if (result != ESP_OK) {
        report["panicStorageError"] = esp_err_to_name(result);
        return;
    }
    auto panic = report["lastPanic"].to<JsonObject>();
    summary.exc_task[sizeof(summary.exc_task) - 1] = 0;
    summary.app_elf_sha256[sizeof(summary.app_elf_sha256) - 1] = 0;
    panic["task"] = summary.exc_task;
    panic["firmwareElf"] = reinterpret_cast<char*>(summary.app_elf_sha256);
    panic["pc"] = summary.exc_pc;
    panic["exceptionCause"] = summary.ex_info.exc_cause;
    panic["faultAddress"] = summary.ex_info.exc_vaddr;
    panic["backtraceCorrupt"] = summary.exc_bt_info.corrupted;
    auto trace = panic["backtrace"].to<JsonArray>();
    for (size_t i = 0; i < summary.exc_bt_info.depth && i < sizeof(summary.exc_bt_info.bt) / sizeof(uint32_t); ++i)
        trace.add(summary.exc_bt_info.bt[i]);
}
} // namespace

uint32_t crash_log_begin() {
    prefsOpen = prefs.begin("sleep_diag", false);
    uint32_t last = 0;
    for (size_t i = 0; prefsOpen && i < bootCount; ++i) {
        char key[8];
        keyFor(i, key);
        BootRecord record{};
        if (prefs.isKey(key) && prefs.getBytesLength(key) == sizeof(record) &&
            prefs.getBytes(key, &record, sizeof(record)) == sizeof(record) &&
            record.version == recordVersion && record.number && (record.number - 1) % bootCount == i) {
            record.firmware[sizeof(record.firmware) - 1] = 0;
            boots[i] = record;
            if (record.number > last) last = record.number;
        }
    }
    currentBoot = last + 1;
    auto& boot = current();
    boot = {};
    boot.version = recordVersion;
    boot.number = currentBoot;
    boot.reason = esp_reset_reason();
    const auto& hash = esp_ota_get_app_description()->app_elf_sha256;
    const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < sizeof(hash); ++i) {
        boot.firmware[2 * i] = digits[hash[i] >> 4];
        boot.firmware[2 * i + 1] = digits[hash[i] & 15];
    }
    if (last && boot.reason != ESP_RST_POWERON && retained.sample.boot == last &&
        retained.checksum == checksum(retained.sample))
        boot.previous = retained.sample;
    retained = {};
    saveCurrent();
    return currentBoot;
}

void crash_log_observe(bool sessionOn) {
    // No periodic flash writes. Commit the boot's wall time once NTP becomes available.
    time_t now = time(nullptr);
    uint32_t epoch = now >= 1609459200 ? uint32_t(now) : 0;
    uint32_t uptime = uint32_t(esp_timer_get_time() / 1000000);
    retained.sample = {currentBoot, uptime, epoch, ESP.getFreeHeap(), ESP.getMinFreeHeap(), sessionOn};
    retained.checksum = checksum(retained.sample);
    if (epoch && !current().startEpoch) {
        std::lock_guard<std::mutex> guard(bootLock);
        current().startEpoch = epoch - uptime;
        saveCurrent();
    }
}

void crash_log_report(JsonDocument& report) {
    {
        std::lock_guard<std::mutex> guard(bootLock);
        report["currentBoot"] = currentBoot;
        if (!bootSaved) report["bootStorageError"] = "Could not save this boot to NVS";
        auto history = report["boots"].to<JsonArray>();
        const size_t count = currentBoot < bootCount ? currentBoot : bootCount;
        for (size_t i = 0; i < count; ++i) {
            uint32_t number = currentBoot - count + 1 + i;
            const auto& b = boots[(number - 1) % bootCount];
            if (b.number != number) continue;
            auto row = history.add<JsonObject>();
            row["boot"] = number;
            row["reason"] = reasonName(b.reason);
            row["resetCode"] = b.reason;
            row["firmwareElf"] = b.firmware;
            if (b.startEpoch) row["startEpoch"] = b.startEpoch;
            const auto& s = b.previous;
            if (!s.boot) continue;
            auto prev = row["previousObservation"].to<JsonObject>();
            prev["boot"] = s.boot;
            prev["uptimeSeconds"] = s.uptimeSeconds;
            prev["freeHeap"] = s.freeHeap;
            prev["minFreeHeap"] = s.minHeap;
            prev["sessionOn"] = bool(s.sessionOn);
            if (s.epoch) prev["epoch"] = s.epoch;
        }
    }
    addPanicSummary(report);
}
