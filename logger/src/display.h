// Onboard 160x80 TFT status screen (RocketLoggerV2.md 3.9).
#pragma once
#include <stdint.h>

void displayBegin();
void displayUpdate(uint32_t nowMs);
