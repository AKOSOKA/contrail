// LoRa telemetry downlink + ACK listening for link status (RocketLoggerV2.md 3.10).
// The radio sits in receive between telemetry packets so it hears the ground
// station's ACKs; "link up" = an ACK for this link id within LINK_TIMEOUT_MS.
#pragma once
#include <stdint.h>
#include "packet.h"

void telemetryBegin(float freqMhz, uint8_t linkId);
void telemetrySetFrequency(float freqMhz);
void telemetrySetLinkId(uint8_t linkId);
// Service radio interrupts and send a packet when one is due. Call often.
void telemetryService(uint32_t nowMs, uint8_t rateHz);
