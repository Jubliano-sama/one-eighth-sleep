#include "history_stream.h"
#include <algorithm>

HistoryStream::HistoryStream()
    : count(temp_history_window(first)), ambientCount(ambient_history_window(ambientFirst)) {}
HistoryStream::HistoryStream(const SessionReader& source)
    : saved(source), count(source.header.entryCount), ambientCount(0) {}

static float unpack(int16_t value) {
    return value == INT16_MIN ? NAN : value / 10.0f;
}

static void decimal(char (&out)[20], float value) {
    if (isfinite(value))
        snprintf(out, sizeof(out), "%.1f", value);
    else
        strcpy(out, "null");
}

void HistoryStream::nextToken() {
    offset = 0;
    if (phase == Header) {
        if (saved.file) {
            snprintf(token, sizeof(token), "{\"epoch\":%u,\"intervalMs\":%u,\"data\":[",
                     saved.header.startEpoch, saved.header.intervalMs);
        } else {
            snprintf(token, sizeof(token), "{\"intervalMs\":%u,\"data\":[",
                     unsigned(TEMP_HISTORY_INTERVAL_MS));
        }
        phase = Samples;
    } else if (phase == Samples && index < count) {
        TempHistoryEntry e{};
        uint32_t seconds = 0;
        if (saved.file) {
            TempHistoryCompact c;
            if (!saved.next(index, c, seconds)) {
                // The HTTP client must see an incomplete document on a read failure.
                phase = Done;
                length = 0;
                return;
            }
            e = {unpack(c.temp_x10), unpack(c.target_x10), unpack(c.ambient_x10),
                 c.peltierDuty,      c.peltierMode,        c.occupied};
        } else {
            while (!temp_history_read(first + index, &e)) {
                if (++index == count) {
                    nextToken(); // Move to the ambient header.
                    return;
                }
            }
        }
        char actual[20], target[20], ambient[20], timeField[24] = "", ambientField[28] = "";
        decimal(actual, e.temperature);
        decimal(target, e.target);
        if (isfinite(e.ambient)) {
            decimal(ambient, e.ambient);
            snprintf(ambientField, sizeof(ambientField), ",\"a\":%s", ambient);
        }
        if (saved.file)
            snprintf(timeField, sizeof(timeField), ",\"s\":%u", seconds);
        int power = (e.peltierDuty * 100 + 127) / 255;
        if (e.peltierMode == 2)
            power = -power;
        else if (!e.peltierMode)
            power = 0;
        snprintf(token, sizeof(token), "%s{\"t\":%s,\"g\":%s,\"p\":%d,\"o\":%u%s%s}", emitted ? "," : "",
                 actual, target, power, e.occupied, ambientField, timeField);
        ++index;
        emitted = true;
    } else if (phase == Samples && !saved.file) {
        snprintf(token, sizeof(token), "],\"ambientIntervalMs\":%u,\"ambient\":[",
                 unsigned(AMBIENT_HISTORY_INTERVAL_MS));
        index = 0;
        phase = AmbientSamples;
    } else if (phase == AmbientSamples && index < ambientCount) {
        float value = NAN;
        ambient_history_read(ambientFirst + index, &value);
        char number[20];
        decimal(number, value);
        snprintf(token, sizeof(token), "%s%s", index ? "," : "", number);
        ++index;
    } else {
        strcpy(token, "]}");
        phase = Done;
    }
    length = strlen(token);
}

size_t HistoryStream::read(uint8_t* buffer, size_t capacity) {
    size_t written = 0;
    while (written < capacity) {
        if (offset == length) {
            if (phase == Done)
                break;
            nextToken();
        }
        size_t n = std::min(length - offset, capacity - written);
        memcpy(buffer + written, token + offset, n);
        offset += n;
        written += n;
    }
    return written;
}
