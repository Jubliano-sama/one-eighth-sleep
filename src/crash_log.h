#pragma once

#include <ArduinoJson.h>

// Record the reset before initializing the display, sensors or filesystem.
uint32_t crash_log_begin();
void crash_log_observe(bool sessionOn);
void crash_log_report(JsonDocument& report);
