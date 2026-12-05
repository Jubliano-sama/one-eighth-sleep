#pragma once
#include "FS.h"
#include <fstream>
struct Preferences {
    void begin(const char*, bool) {}
    static std::string path(const char* k) {
        return std::string("nvs/") + k;
    }
    size_t putBytes(const char* k, const void* p, size_t n) {
        if (std::filesystem::exists("deny-writes") || std::filesystem::exists(std::string("deny-") + k))
            return 0;
        File f(path(k), "wb");
        return f.write((const uint8_t*)p, n);
    }
    size_t getBytes(const char* k, void* p, size_t n) {
        return File(path(k), "rb").read((uint8_t*)p, n);
    }
    size_t getBytesLength(const char* k) {
        return File(path(k), "rb").size();
    }
    size_t putString(const char* k, const String& s) {
        return putBytes(k, s.c_str(), s.size());
    }
    String getString(const char* k, const char* fallback) {
        std::ifstream f(path(k));
        return f ? String(std::istreambuf_iterator<char>(f), {}) : String(fallback);
    }
    bool isKey(const char* k) { return std::filesystem::exists(path(k)); }
    bool remove(const char* k) {
        return !std::filesystem::exists("deny-writes") && std::filesystem::remove(path(k));
    }
    bool clear() {
        if (std::filesystem::exists("deny-writes")) return false;
        for (auto& f : std::filesystem::directory_iterator("nvs"))
            std::filesystem::remove(f.path());
        return true;
    }
#define TEST_PREF_TYPE(Name, Type)                                                                      \
    size_t put##Name(const char* k, Type v) {                                                           \
        return putBytes(k, &v, sizeof(v));                                                              \
    }                                                                                                   \
    Type get##Name(const char* k, Type fallback) {                                                      \
        Type v;                                                                                         \
        return getBytes(k, &v, sizeof(v)) == sizeof(v) ? v : fallback;                                  \
    }
    TEST_PREF_TYPE(Float, float)
    TEST_PREF_TYPE(UChar, uint8_t)
    TEST_PREF_TYPE(Bool, bool)
    TEST_PREF_TYPE(UShort, uint16_t)
    TEST_PREF_TYPE(UInt, uint32_t)
#undef TEST_PREF_TYPE
};
