#include <math.h>
#include <stdio.h>
#include <string.h>
#include "telemetry.h"

static const float G = 9.80665f;

bool decodeTelemetry(const uint8_t *buf, size_t len, Telemetry &out) {
    static const uint8_t linkId = linkIdFromPhrase(LINK_PHRASE_DEFAULT);
    if (len != sizeof(TelemetryPacket) || buf[0] != PACKET_MAGIC || buf[1] != PACKET_VERSION) return false;
    TelemetryPacket p;
    memcpy(&p, buf, sizeof(p));
    if (p.type != PACKET_TYPE_TELEMETRY || p.link_id != linkId) return false;
    out.seq = p.seq;
    out.fix = p.flags & TLM_FLAG_FIX;
    out.sats = p.sats;
    out.lat = p.lat_e7 / 1e7;
    out.lon = p.lon_e7 / 1e7;
    out.altM = p.gnss_alt_m;
    out.loggerUptimeMs = p.uptime_ms;
    out.state = p.state;
    out.flags = p.flags;
    out.hdop = p.hdop_x10 == 255 ? NAN : p.hdop_x10 / 10.0f;
    out.kfAltM = p.kf_h_cm / 100.0f;
    out.kfVelMs = p.kf_v_dms / 10.0f;
    out.baroAltM = p.baro_h_cm / 100.0f;
    for (int i = 0; i < 3; i++) out.acc[i] = p.acc_cg[i] / 100.0f * G;
    out.highG = p.highg_cg / 100.0f;
    out.tiltDeg = p.tilt_cdeg / 100.0f;
    out.battV = p.batt_mv / 1000.0f;
    out.tempC = p.temp_c;
    out.upRssi = p.up_rssi;
    return true;
}

// The first seven keep the v1 order so $TLM lines that arrive before a $HDR still parse.
const char TELEMETRY_FIELD_NAMES[] =
    "seq,fix,sats,lat,lon,gnss_alt_m,uptime_ms,state,flags,hdop,kf_alt_m,kf_vel_ms,baro_alt_m,"
    "ax,ay,az,accel_ms2,high_g,tilt_deg,batt_v,temp_c,logger_link,up_rssi";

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
    line.addUInt(t.state);
    line.addUInt(t.flags);
    line.addFloat(t.hdop, 1);
    line.addFloat(t.kfAltM, 2);
    line.addFloat(t.kfVelMs, 1);
    line.addFloat(t.baroAltM, 2);
    for (int i = 0; i < 3; i++) line.addFloat(t.acc[i], 2);
    line.addFloat(sqrtf(t.acc[0] * t.acc[0] + t.acc[1] * t.acc[1] + t.acc[2] * t.acc[2]), 2);
    line.addFloat(t.highG, 2);
    line.addFloat(t.tiltDeg, 1);
    line.addFloat(t.battV, 2);
    line.addInt(t.tempC);
    line.addUInt((t.flags & TLM_FLAG_LINK_UP) ? 1 : 0);
    if (t.upRssi) line.addInt(t.upRssi);
    else line.addEmpty();
}
