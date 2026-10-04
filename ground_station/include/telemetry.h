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
    // packet v2
    uint8_t  state;           // flight state (packet.h / flight_types.h order)
    uint8_t  flags;           // TLM_FLAG_*
    float    hdop;            // NaN when unknown
    float    kfAltM, kfVelMs; // Kalman height above the pad, vertical velocity
    float    baroAltM;        // barometric height above the pad
    float    acc[3];          // LSM6DSO32 acceleration, m/s^2
    float    highG;           // ADXL375 peak |a| since the previous packet, g
    float    tiltDeg;
    float    battV;
    int8_t   tempC;
    int8_t   upRssi;          // RSSI of our ACKs at the logger, 0 = none heard
};

// True when buf holds a well-formed telemetry packet for this link (length, magic,
// version, type, link id derived from LINK_PHRASE_DEFAULT).
bool decodeTelemetry(const uint8_t *buf, size_t len, Telemetry &out);

// Names of the fields appendTelemetryFields writes, comma-separated, same order.
// Sent in the $HDR line so the GUI can map $TLM fields by name.
extern const char TELEMETRY_FIELD_NAMES[];

// Appends the packet fields to a $TLM line, in packet.h order.
void appendTelemetryFields(const Telemetry &t, SerialLine &line);
