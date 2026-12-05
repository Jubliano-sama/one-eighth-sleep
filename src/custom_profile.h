#ifndef CUSTOM_PROFILE_H
#define CUSTOM_PROFILE_H

#include <Arduino.h>
#include "storage.h"

// Initialize custom profile from storage
void custom_profile_init(void);

// Update the profile (called periodically)
void custom_profile_loop(void);
int32_t custom_profile_get_elapsed_minutes();

// Set/get profile configuration (by index, 0-4)
bool custom_profile_points_valid(const CustomProfile& cfg);
bool custom_profile_set(const CustomProfile* profile, uint8_t index);
void custom_profile_get(CustomProfile* profile, uint8_t index);

// Get/set active profile index
void custom_profile_set_active(uint8_t index);
uint8_t custom_profile_get_active(void);

// Start a sleep session. If preWarm=true, system heats/cools to first
// profile point before starting the elapsed timer. PID state persists
// through the transition so there's no oscillation.
void custom_profile_start_session(bool useProfile, bool preWarm, uint16_t wakeMinutes, uint32_t elapsedMs, int32_t offsetSec = 0);
void custom_profile_stop_session();

// End pre-warm phase and start the profile elapsed timer.
// Called when user presses "I'm in bed" button.
void custom_profile_end_prewarm(void);

// Returns true if currently in pre-warm phase (before profile starts)
bool custom_profile_is_prewarming(void);

// Check if profile is active and should override other sources
bool custom_profile_is_active(void);

// Get current target temperature from profile
// Returns NAN if profile is disabled or outside sleep window
float custom_profile_get_target(void);

// Get current sleep session progress (0.0 to 1.0)
// Returns -1 if not in a sleep session
float custom_profile_get_progress(void);

#endif // CUSTOM_PROFILE_H
