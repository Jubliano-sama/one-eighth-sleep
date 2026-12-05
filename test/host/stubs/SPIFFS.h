#pragma once
#include "FS.h"
struct TestFS {
    bool failRename = false, mountFails = false;
    bool allowFormat = false;
    bool begin(bool format) {
        if (mountFails && format && allowFormat) {
            for (const auto& f : std::filesystem::directory_iterator("flash")) std::filesystem::remove(f.path());
            mountFails = false;
        }
        if (mountFails && format)
            std::abort(); // The test partition contains data.
        return !mountFails;
    }
    static std::string path(const String& s) {
        return std::string("flash") + s;
    }
    bool exists(const String& s) {
        return std::filesystem::exists(path(s));
    }
    File open(const String& s, const char* mode) {
        return File(path(s), mode);
    }
    bool remove(const String& s) {
        return std::filesystem::remove(path(s));
    }
    bool rename(const String& a, const String& b) {
        if (failRename || exists(b))
            return false;
        return !std::rename(path(a).c_str(), path(b).c_str());
    }
    size_t totalBytes() {
        return hostFlashCapacity;
    }
    size_t usedBytes() {
        return hostFlashUsed();
    }
};
inline TestFS SPIFFS;
