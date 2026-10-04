#include <stdio.h>
#include <string.h>
#include "telemetry.h"

bool decodeTelemetry(const uint8_t *buf, size_t len, Telemetry &out) {
    if (len != sizeof(PositionPacket) || buf[0] != PACKET_MAGIC || buf[1] != PACKET_VERSION) return false;
    PositionPacket p;
    memcpy(&p, buf, sizeof(p));
    out.seq = p.seq;
    out.fix = p.flags & PACKET_FLAG_FIX;
    out.sats = p.sats;
    out.lat = p.lat_e7 / 1e7;
    out.lon = p.lon_e7 / 1e7;
    out.altM = p.alt_dm / 10.0f;
    out.loggerUptimeMs = p.uptime_ms;
    return true;
}

const char TELEMETRY_FIELD_NAMES[] = "seq,fix,sats,lat,lon,gnss_alt_m,uptime_ms";

void appendTelemetryFields(const Telemetry &t, SerialLine &line) {
    char d[16];
    line.addUInt(t.seq);
    line.addUInt(t.fix ? 1 : 0);
    line.addUInt(t.sats);
    snprintf(d, sizeof(d), "%.7f", t.lat);   // float would lose precision at 1e-7 deg
    line.addText(d);
    snprintf(d, sizeof(d), "%.7f", t.lon);
    line.addText(d);
    line.addFloat(t.altM, 1);
    line.addUInt(t.loggerUptimeMs);
}
