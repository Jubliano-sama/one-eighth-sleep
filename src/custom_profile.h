#ifndef CUSTOM_PROFILE_H
#define CUSTOM_PROFILE_H

#include <Arduino.h>
#include "storage.h"

// Initialize custom profile from storage
void custom_profile_init(void);

// Update the profile (called periodically)
void custom_profile_loop(void);

// Set/get profile configuration (by index, 0-4)
void custom_profile_set(const CustomProfile* profile, uint8_t index);
void custom_profile_get(CustomProfile* profile, uint8_t index);

// Get/set active profile index
void custom_profile_set_active(uint8_t index);
uint8_t custom_profile_get_active(void);

// Get all profiles (for UI listing)
void custom_profile_get_all(CustomProfile* profiles);

// Check if profile is active and should override other sources
bool custom_profile_is_active(void);

// Get current target temperature from profile
// Returns NAN if profile is disabled or outside sleep window
float custom_profile_get_target(void);

// Get current sleep session progress (0.0 to 1.0)
// Returns -1 if not in a sleep session
float custom_profile_get_progress(void);

#endif // CUSTOM_PROFILE_H
