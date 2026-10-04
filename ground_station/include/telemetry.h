// Decoding of the logger's LoRa telemetry packet (packet.h). When packet.h
// changes, this file and telemetry.cpp are the only ground station code to update.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "packet.h"
#include "serial_proto.h"

struct Telemetry {
    uint16_t seq;
    bool     fix;
    uint8_t  sats;
    double   lat, lon;        // degrees
    float    altM;            // GNSS altitude, metres
    uint32_t loggerUptimeMs;
};

// True when buf holds a well-formed telemetry packet (length, magic, version).
bool decodeTelemetry(const uint8_t *buf, size_t len, Telemetry &out);

// Names of the fields appendTelemetryFields writes, comma-separated, same order.
// Sent in the $HDR line so the GUI can map $TLM fields by name.
extern const char TELEMETRY_FIELD_NAMES[];

// Appends the packet fields to a $TLM line, in packet.h order.
void appendTelemetryFields(const Telemetry &t, SerialLine &line);
