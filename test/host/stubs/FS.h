#pragma once
#include "Arduino.h"
#include <filesystem>
#include <memory>

inline size_t hostFlashWriteBudget = SIZE_MAX;
inline size_t hostFlashCapacity = 128 * 1024;
inline size_t hostFlashUsed() {
    size_t bytes = 0;
    for (const auto& file : std::filesystem::directory_iterator("flash")) bytes += file.file_size();
    return bytes;
}
class File {
    bool onFlash = false;
    std::shared_ptr<FILE> handle;

  public:
    File() = default;
    File(const std::string& path, const char* mode) {
        onFlash = path.compare(0, 6, "flash/") == 0;
        if (auto* f = fopen(path.c_str(), mode))
            handle = {f, fclose};
    }
    explicit operator bool() const {
        return bool(handle);
    }
    size_t read(uint8_t* p, size_t n) {
        return handle ? fread(p, 1, n, handle.get()) : 0;
    }
    size_t write(const uint8_t* p, size_t n) {
        if (!handle) return 0;
        if (onFlash) {
            n = std::min(n, hostFlashWriteBudget);
            flush();
            size_t pos = ftell(handle.get()), current = size(), used = hostFlashUsed();
            size_t free = hostFlashCapacity - std::min(hostFlashCapacity, used);
            size_t end = current + free;
            n = std::min(n, end - std::min(end, pos));
        }
        size_t written = fwrite(p, 1, n, handle.get());
        if (onFlash) { hostFlashWriteBudget -= written; flush(); }
        return written;
    }
    void flush() {
        if (handle)
            fflush(handle.get());
    }
    bool seek(size_t n) {
        return handle && !fseek(handle.get(), n, SEEK_SET);
    }
    size_t size() {
        if (!handle)
            return 0;
        long pos = ftell(handle.get());
        fseek(handle.get(), 0, SEEK_END);
        size_t bytes = ftell(handle.get());
        seek(pos);
        return bytes;
    }
    void close() {
        handle.reset();
    }
};
