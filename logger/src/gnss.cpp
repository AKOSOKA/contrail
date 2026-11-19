#include "gnss.h"
#include <Arduino.h>
#include <TinyGPSPlus.h>
#include "app.h"
#include "config.h"

static HardwareSerial gnssSerial(1);
static TinyGPSPlus gps;
// Fields TinyGPSPlus does not decode itself. The UC6580 talks multi-constellation
// ("GN") but may fall back to "GP", so watch both.
static TinyGPSCustom ggaQualityGN(gps, "GNGGA", 6), ggaQualityGP(gps, "GPGGA", 6);
static TinyGPSCustom gsaTypeGN(gps, "GNGSA", 2), gsaTypeGP(gps, "GPGSA", 2);
static TinyGPSCustom gsaPdopGN(gps, "GNGSA", 15), gsaPdopGP(gps, "GPGSA", 15);
// Satellites in view (GSV field 3), one sentence family per constellation. Only GSV
// reports satellites before a fix: GGA's count is "in use", which is 0 until it locks.
static TinyGPSCustom gsvView[] = {
    {gps, "GPGSV", 3}, {gps, "GLGSV", 3}, {gps, "GAGSV", 3}, {gps, "BDGSV", 3},
    {gps, "GBGSV", 3}, {gps, "GQGSV", 3}, {gps, "GIGSV", 3},
};
static uint32_t lastByteMs = 0, lastStatusMs = 0;
static const uint32_t GNSS_SILENT_MS = 3000;   // no NMEA bytes for this long = receiver not talking

static uint8_t satsInView() {
    unsigned n = 0;
    for (auto &c : gsvView)
        if (c.isValid() && c.age() < 5000) n += atoi(c.value());
    return n > 255 ? 255 : n;
}

void gnssBegin() {
    gnssSerial.setRxBufferSize(2048);   // the comms task can be busy drawing the screen
    gnssSerial.begin(GNSS_BAUD, SERIAL_8N1, GNSS_RX, GNSS_TX);
}

static const char *pick(TinyGPSCustom &a, TinyGPSCustom &b) {
    if (a.isValid() && (!b.isValid() || a.age() <= b.age())) return a.value();
    return b.isValid() ? b.value() : "";
}

bool gnssPoll(uint32_t nowMs) {
    bool gotBytes = false;
    while (gnssSerial.available()) {
        gps.encode(gnssSerial.read());
        gotBytes = true;
    }
    if (gotBytes) lastByteMs = nowMs;
    bool silent = lastByteMs == 0 || nowMs - lastByteMs > GNSS_SILENT_MS;

    if (!gps.location.isUpdated()) {
        // No new position: still refresh the pre-fix status (satellites in view, used
        // count, receiver talking) a few times a second, and keep the fix flag honest
        // when the receiver stops talking.
        if (nowMs - lastStatusMs >= 250) {
            lastStatusMs = nowMs;
            uint8_t view = satsInView();
            uint8_t used = gps.satellites.isValid() && gps.satellites.age() < 3000 ? gps.satellites.value() : 0;
            portENTER_CRITICAL(&gLock);
            if (app.gnss.fix && nowMs - app.gnss.lastFixMs > 3000) app.gnss.fix = false;
            app.gnss.silent = silent;
            app.gnss.satsView = view;
            if (!app.gnss.fix) app.gnss.sats = used;
            portEXIT_CRITICAL(&gLock);
        }
        return false;
    }

    GnssInfo g;
    portENTER_CRITICAL(&gLock);
    g = app.gnss;
    portEXIT_CRITICAL(&gLock);

    g.fix = gps.location.isValid() && gps.location.age() < 3000;
    g.lat = gps.location.lat();
    g.lon = gps.location.lng();
    g.altM = gps.altitude.isValid() ? gps.altitude.meters() : 0;
    g.sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
    g.hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 0;
    g.speedMs = gps.speed.isValid() ? gps.speed.mps() : 0;
    g.courseDeg = gps.course.isValid() ? gps.course.deg() : 0;
    g.utcTime = gps.time.isValid() ? gps.time.value() : 0;
    g.utcDate = gps.date.isValid() ? gps.date.value() : 0;
    g.fixQuality = atoi(pick(ggaQualityGN, ggaQualityGP));
    g.fixType = atoi(pick(gsaTypeGN, gsaTypeGP));
    g.pdop = atof(pick(gsaPdopGN, gsaPdopGP));
    g.satsView = satsInView();
    g.silent = silent;
    g.updates++;
    if (g.fix) g.lastFixMs = nowMs;

    portENTER_CRITICAL(&gLock);
    app.gnss = g;
    portEXIT_CRITICAL(&gLock);
    return true;
}
