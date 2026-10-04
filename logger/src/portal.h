// WiFi access point + web config portal for on-the-pad checks (RocketLoggerV2.md 3.8).
#pragma once
#include <stdint.h>

void portalStart();
void portalStop();
bool portalRunning();
void portalService();
