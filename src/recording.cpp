#include "recording.h"
#include <SPIFFS.h>
#include <mutex>
#include <atomic>
#include "sys_log.h"

static constexpr uint32_t legacyMagic = 0x534C4550;
static constexpr uint32_t timedMagic = 0x534C5032;
static constexpr uint32_t intervalMs = TEMP_HISTORY_INTERVAL_MS * SESSION_DOWNSAMPLE;
struct __attribute__((packed)) TimedSample {
    uint32_t seconds;
    TempHistoryCompact value;
};

struct SegmentMetadata { uint32_t sessionEpoch, sequence; };
static constexpr uint32_t segmentMagic = 0x534C5033;
static std::shared_ptr<uint8_t> slotLeases[SESSION_SLOT_COUNT];
static std::mutex lock;
static bool mounted;
static int pendingSlot = -1;
static bool recording;
static bool sampled, writeFailed;
static uint32_t originMillis, lastSampleMs;
static const char* error;
static std::atomic<uint32_t> revision{0};
uint32_t recording_revision() {
    return revision;
}

static String filename(int slot, bool pending = false) {
    return "/session_" + String(slot) + (pending ? ".part" : ".bin");
}

static bool fail(const char* message) {
    if (!error || strcmp(error, message))
        sys_log(LOG_WARN, "%s", message);
    error = message;
    return false;
}

bool SessionReader::next(uint16_t index, TempHistoryCompact& sample, uint32_t& seconds) {
    if (!file || index >= header.entryCount)
        return false;
    if (header.magic != legacyMagic) {
        TimedSample row;
        if (file.read((uint8_t*)&row, sizeof(row)) != sizeof(row))
            return false;
        sample = row.value;
        seconds = row.seconds;
    } else {
        if (file.read((uint8_t*)&sample, sizeof(sample)) != sizeof(sample))
            return false;
        seconds = uint32_t(index) * (header.intervalMs / 1000);
    }
    return true;
}

static bool open_path(const String& path, SessionReader& r) {
    if (!mounted || !SPIFFS.exists(path))
        return false;
    r.file = SPIFFS.open(path, "r");
    auto& h = r.header;
    if (!r.file || r.file.read((uint8_t*)&h, sizeof(h)) != sizeof(h) || !h.intervalMs)
        return false;
    if (h.magic == segmentMagic) {
        SegmentMetadata meta{};
        if (r.file.read((uint8_t*)&meta, sizeof(meta)) != sizeof(meta)) return false;
        r.sessionEpoch = meta.sessionEpoch;
        r.sequence = meta.sequence;
        r.dataOffset += sizeof(meta);
    } else r.sessionEpoch = h.startEpoch;
    size_t payload = r.file.size() - r.dataOffset;
    if (h.magic == legacyMagic) {
        size_t available = payload / sizeof(TempHistoryCompact);
        if (available < h.entryCount) {
            r.partial = true;
            h.entryCount = static_cast<uint16_t>(available);
        }
        if (h.entryCount == 0)
            return false;
        r.durationSeconds = uint32_t(h.entryCount) * (h.intervalMs / 1000);
    } else if (h.magic == timedMagic || h.magic == segmentMagic) {
        size_t count = payload / sizeof(TimedSample);
        if (count > UINT16_MAX)
            return false;
        h.entryCount = count;
        r.partial = payload % sizeof(TimedSample) != 0;
        if (count) {
            if (!r.file.seek(r.dataOffset + (count - 1) * sizeof(TimedSample)) ||
                r.file.read((uint8_t*)&r.durationSeconds, sizeof(uint32_t)) != sizeof(uint32_t))
                return false;
        }
    } else
        return false;
    return r.file.seek(r.dataOffset);
}

bool session_open(uint8_t slot, SessionReader& reader) {
    std::lock_guard<std::mutex> guard(lock);
    if (slot >= SESSION_SLOT_COUNT)
        return false;
    const String path = filename(slot);
    // An interrupted rotation keeps the previous archive readable.
    reader = {};
    if (!open_path(path, reader) || !reader.header.entryCount) {
        reader = {};
        if (!open_path(path + ".bak", reader) || !reader.header.entryCount) return false;
    }
    reader.slotLease = slotLeases[slot];
    return true;
}

bool session_delete(uint8_t slot) {
    std::lock_guard<std::mutex> guard(lock);
    if (!mounted || slot >= SESSION_SLOT_COUNT || slotLeases[slot].use_count() > 1)
        return false;
    String path = filename(slot);
    String backup = path + ".bak";
    if (SPIFFS.exists(backup) && !SPIFFS.remove(backup))
        return false;
    if (SPIFFS.exists(path) && !SPIFFS.remove(path))
        return false;
    ++revision;
    return true;
}

// A reset between the two rename operations can leave the backup as the only archive.
static bool recover_archive(const String& path, const String& backup) {
    if (!SPIFFS.exists(backup)) return true;
    SessionReader reader;
    if (open_path(path, reader) && reader.header.entryCount && !reader.partial)
        return SPIFFS.remove(backup);
    if (!reader.file && SPIFFS.exists(path)) return false;
    reader = {};
    bool intact = open_path(backup, reader) && reader.header.entryCount;
    if (!reader.file) return false;
    reader.file.close();
    if (!intact) return SPIFFS.remove(backup);
    return (!SPIFFS.exists(path) || SPIFFS.remove(path)) && SPIFFS.rename(backup, path);
}

void recording_init(bool ready) {
    std::lock_guard<std::mutex> guard(lock);
    mounted = ready;
    recording = false;
    pendingSlot = -1;
    error = ready ? nullptr : "Recording storage could not be mounted.";
    if (ready) {
        for (int i = 0; i < SESSION_SLOT_COUNT; ++i) {
            String path = filename(i);
            String backup = path + ".bak";
            if (!slotLeases[i]) slotLeases[i] = std::make_shared<uint8_t>(i);
            if (slotLeases[i].use_count() > 1) continue;
            String part = filename(i, true);
            if (SPIFFS.exists(part)) {
                SessionReader r;
                if (open_path(part, r) || !r.file) pendingSlot = i;
                else { r.file.close(); SPIFFS.remove(part); }
            }
            recover_archive(path, backup);
        }
    }
}

static bool finish_locked() {
    recording = false;
    if (!mounted)
        return false;
    if (pendingSlot < 0)
        return true;
    String part = filename(pendingSlot, true);
    SessionReader reader;
    bool valid = open_path(part, reader);
    if (!reader.file && SPIFFS.exists(part)) return fail("Recording is temporarily unreadable.");
    bool empty = !valid || reader.header.entryCount == 0;
    reader.file.close();
    if (empty) {
        if (!SPIFFS.remove(part))
            return fail("Empty recording could not be closed.");
    } else {
        if (slotLeases[pendingSlot].use_count() > 1) return fail("Recording saved; archive download in progress.");
        String dest = filename(pendingSlot);
        String backup = dest + ".bak";
        if (!recover_archive(dest, backup)) return fail("Recording archive recovery is pending.");
        if (SPIFFS.exists(dest)) {
            if (!SPIFFS.rename(dest, backup))
                return fail("Recording is on flash. The previous archive could not be rotated.");
        }
        if (!SPIFFS.rename(part, dest)) {
            if (SPIFFS.exists(backup))
                SPIFFS.rename(backup, dest);
            return fail("Recording is on flash but could not be filed in its slot.");
        }
        if (SPIFFS.exists(backup))
            SPIFFS.remove(backup);
        ++revision;
    }
    pendingSlot = -1;
    if (!writeFailed)
        error = nullptr;
    return true;
}

bool recording_finish() {
    std::lock_guard<std::mutex> guard(lock);
    return finish_locked();
}

static void start_locked(uint32_t epoch, uint32_t sessionEpoch) {
    if (!finish_locked()) return;
    int slot = -1;
    uint32_t newest = 0;
    uint64_t oldest = UINT64_MAX;
    for (int i = 0; i < SESSION_SLOT_COUNT; ++i) {
        SessionReader r;
        bool exists = open_path(filename(i), r);
        if (!exists && !r.file && SPIFFS.exists(filename(i))) continue;
        newest = std::max(newest, r.sequence);
        if (slotLeases[i].use_count() > 1) continue;
        // Empty slots first, then legacy archives, then sequenced segments.
        uint64_t age = !exists ? 0 : r.sequence ? (uint64_t(1) << 32) + r.sequence : uint64_t(r.header.startEpoch) + 1;
        if (age < oldest) { oldest = age; slot = i; }
    }
    if (slot < 0) { fail("All recording slots have active downloads."); return; }
    originMillis = millis();
    SessionHeader h{segmentMagic, epoch, originMillis, intervalMs, 0};
    SegmentMetadata meta{sessionEpoch, newest + 1};
    String part = filename(slot, true);
    File f = SPIFFS.open(part, "w");
    bool ok = f && f.write((const uint8_t*)&h, sizeof(h)) == sizeof(h) &&
              f.write((const uint8_t*)&meta, sizeof(meta)) == sizeof(meta);
    if (ok) {
        f.flush();
        ok = f.size() == sizeof(h) + sizeof(meta);
    }
    f.close();
    if (!ok) {
        if (SPIFFS.exists(part))
            SPIFFS.remove(part);
        fail("Could not start recording on flash.");
        return;
    }
    pendingSlot = slot;
    recording = true;
    sampled = false;
    writeFailed = false;
    error = nullptr;
}

void recording_start(uint32_t epoch) {
    std::lock_guard<std::mutex> guard(lock);
    start_locked(epoch, epoch);
}

bool recording_set_start_epoch(uint32_t epoch) {
    std::lock_guard<std::mutex> guard(lock);
    if (!recording) return true;
    File f = SPIFFS.open(filename(pendingSlot, true), "r+");
    return f && f.seek(sizeof(SessionHeader)) &&
           f.write(reinterpret_cast<const uint8_t*>(&epoch), sizeof(epoch)) == sizeof(epoch) &&
           f.seek(offsetof(SessionHeader, startEpoch)) &&
           f.write(reinterpret_cast<const uint8_t*>(&epoch), sizeof(epoch)) == sizeof(epoch);
}

void recording_resume(uint32_t epoch, uint32_t elapsedSeconds) {
    std::lock_guard<std::mutex> guard(lock);
    SessionReader r;
    if (pendingSlot >= 0 && open_path(filename(pendingSlot, true), r) && r.header.magic != legacyMagic &&
        r.sessionEpoch == epoch && r.header.startEpoch >= epoch && r.header.startEpoch - epoch <= elapsedSeconds &&
        r.durationSeconds <= elapsedSeconds - (r.header.startEpoch - epoch) && !r.partial) {
        originMillis = millis() - (elapsedSeconds - (r.header.startEpoch - epoch)) * 1000UL;
        sampled = r.header.entryCount != 0;
        lastSampleMs = originMillis + r.durationSeconds * 1000UL;
        recording = true;
        return;
    }
    // Preserve any complete samples from a torn tail, then start a new segment.
    r.file.close();
    start_locked(epoch + elapsedSeconds, epoch);
}

void recording_sample(const TempHistoryCompact& sample) {
    std::lock_guard<std::mutex> guard(lock);
    uint32_t now = millis();
    if (!recording || (sampled && uint32_t(now - lastSampleMs) < intervalMs))
        return;
    TimedSample row{uint32_t(now - originMillis) / 1000, sample};
    File f = SPIFFS.open(filename(pendingSlot, true), "r+");
    if (!f) {
        fail("Recording storage busy. Retrying the next sample.");
        return;
    }
    size_t before = f.size();
    bool ok = before >= sizeof(SessionHeader) && f.seek(before) &&
              f.write((const uint8_t*)&row, sizeof(row)) == sizeof(row);
    if (ok) {
        f.flush();
        ok = f.size() == before + sizeof(row);
    }
    if (!ok) {
        recording = false; // Never append after a torn row.
        writeFailed = true;
        fail("Recording stopped early because flash could not be written.");
        return;
    }
    f.close();
    sampled = true;
    error = nullptr;
    lastSampleMs = now;
}

const char* recording_error() {
    std::lock_guard<std::mutex> guard(lock);
    return error;
}

size_t recording_reserve_bytes() {
    return 24UL * 3600000 / intervalMs * sizeof(TimedSample) + 4096;
}
