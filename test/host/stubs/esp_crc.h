#pragma once
#include <cstdint>
#include <zlib.h>

inline uint32_t esp_crc32_le(uint32_t initial, const uint8_t* data, uint32_t length) {
    return crc32(initial, data, length);
}
