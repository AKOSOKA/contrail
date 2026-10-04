// UC6580 GNSS: NMEA parsing plus the fix-quality fields the log needs (3.6).
#pragma once
#include <stdint.h>

void gnssBegin();
// Parse pending NMEA. Returns true when a new location update arrived.
bool gnssPoll(uint32_t nowMs);
