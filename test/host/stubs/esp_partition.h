#pragma once
#include "Arduino.h"
struct esp_partition_t {
    size_t size, address;
};
enum { ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, ESP_OK };
inline const esp_partition_t* esp_partition_find_first(int, int, const char*) {
    static esp_partition_t part{0xe0000, 0x310000};
    return &part;
}
inline size_t hostFirstProgrammedByte;
inline int esp_partition_read(const esp_partition_t*, size_t offset, void* p, size_t n) {
    for (size_t i = 0; i < n; ++i) ((uint8_t*)p)[i] = offset+i < hostFirstProgrammedByte ? 0xff : 0x5a;
    return ESP_OK;
}
