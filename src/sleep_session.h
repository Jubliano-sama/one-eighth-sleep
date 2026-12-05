#pragma once

#include "storage.h"
#include "thermal_alarm.h"
bool sleep_set_alarm(const ThermalAlarmConfig& alarm);
enum class AlarmShiftResult { Shifted, Unavailable, Past, SaveFailed };
AlarmShiftResult sleep_shift_alarm(bool later);

enum OperatingMode { MODE_OFF, MODE_ON };
void sleep_session_init();
void sleep_session_tick();
void sleep_control_tick(float waterTemp);
SleepSettings sleep_defaults();
SleepSettings sleep_legacy_settings();
bool sleep_start(const SleepSettings& settings, bool inBed);
bool sleep_stop();
bool sleep_set_occupied(bool occupied, bool startProfile = false);
bool sleep_set_profile(bool custom, uint8_t profileIndex, float target = NAN);
bool sleep_shift_profile_minutes(int32_t deltaMinutes);
bool sleep_adjust_warm(int8_t deltaSteps);
float sleep_warm_offset();
bool sleep_set_warm(bool enabled);
uint32_t sleep_warm_seconds();
bool sleep_waiting_for_clock();
void sleep_note_activity(float target);
OperatingMode sleep_mode();
void sleep_schedule_transition(const ScheduleEntry& entry, uint32_t occurrence);
bool sleep_scan_target(float target);
bool sleep_set_scan_active(bool active);
unsigned long sleep_last_activity_ms();
unsigned long sleep_auto_off_ms();
void sleep_set_auto_off_ms(unsigned long value);
