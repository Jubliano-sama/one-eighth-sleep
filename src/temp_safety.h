#ifndef TEMP_SAFETY_H
#define TEMP_SAFETY_H

bool temperature_safety_tripped();
bool temp_safety_set_limits(float minTemp, float maxTemp);
void temp_safety_get_limits(float* minTemp, float* maxTemp);
bool temp_safety_limits_valid(float minTemp, float maxTemp);

#endif // TEMP_SAFETY_H
