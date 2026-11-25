// State shared between the logger's tasks.
//   core 1, high priority : sensor task (I2C sampling, estimator, FSM, log records)
//   core 1, low priority  : log writer task (RAM ring -> flash)
//   core 0                : comms task (GNSS, LoRa, screen, WiFi portal)
//   loop()                : USB serial commands
// Everything in `app` is guarded by gLock; take a copy, don't hold the lock.
#pragma once
#include <Arduino.h>
#include "flight_estimator.h"
#include "flight_log.h"
#include "sensors.h"

struct GnssInfo {
    bool     fix = false;          // location valid and fresh
    uint8_t  sats = 0;             // in use (GGA)
    uint8_t  satsView = 0;         // in view (GSV), meaningful before a fix
    bool     silent = true;        // no NMEA from the receiver for 3 s (unpowered / wiring)
    uint8_t  fixQuality = 0;       // GGA
    uint8_t  fixType = 0;          // GSA: 1 none, 2 2D, 3 3D (0 unknown)
    float    hdop = 0, pdop = 0;   // 0 unknown
    double   lat = 0, lon = 0;
    float    altM = 0;
    float    speedMs = 0, courseDeg = 0;
    uint32_t utcTime = 0, utcDate = 0;
    uint32_t updates = 0;          // location updates seen
    uint32_t lastFixMs = 0;
};

struct LinkInfo {
    bool     radioOk = false;
    int16_t  radioErr = 0;
    bool     up = false;           // ground-station ACK within LINK_TIMEOUT_MS
    uint32_t lastAckMs = 0;
    float    upRssi = 0, upSnr = 0;// how the logger hears the ground station
    int8_t   gsRssi = 0;           // how the ground station hears the logger (from the ACK)
    float    gsSnr = 0;
    uint32_t txCount = 0, txErrors = 0, acks = 0;
};

enum PadTempSource : uint8_t {
    PAD_TEMP_DEFAULT = 0,   // 15 C standard atmosphere (no usable reading)
    PAD_TEMP_SENSOR = 1,    // BMP280 at power-on
    PAD_TEMP_PORTAL = 2,    // typed into the WiFi portal
};
static inline const char *padTempSourceName(uint8_t s) {
    return s == PAD_TEMP_SENSOR ? "sensor at power-on" : s == PAD_TEMP_PORTAL ? "portal" : "default 15 C";
}

struct AppState {
    EstimatorSnapshot snap;
    ImuRaw   imu = {};
    HighGRaw highg = {};
    BaroRaw  baro = {};
    float    highgPeak = 0;        // largest |a| from the ADXL375 since the last telemetry packet
    SensorHealth hImu, hHighg, hBaro;
    GnssInfo gnss;
    LinkInfo link;
    float    battV = 0;
    bool     wifiOn = false;
    bool     logging = false;      // records currently going to flash
    bool     calLsm = false, calGyro = false, calAdxl = false;   // stored calibration in use
    bool     alignOk = false;                                    // airframe nose axis measured (`align`)
    bool     imuFifo = false, highgFifo = false;                 // sensors read through their FIFOs
    // Pad air temperature for the baro height scale (see padTempChoose() in main.cpp)
    float    bootTempC = NAN;      // BMP280 reading in the first second after power-on
    float    padTempC = 15.0f;     // value in use
    uint8_t  padTempSrc = PAD_TEMP_DEFAULT;
};

extern AppState app;
extern portMUX_TYPE gLock;
extern Sensors sensors;
extern FlightLog flightLog;

// Requests from the portal / serial console to the sensor task
extern volatile bool reqRecalibrate;
extern volatile bool reqApplySettings;

static inline AppState appCopy() {
    portENTER_CRITICAL(&gLock);
    AppState c = app;
    portEXIT_CRITICAL(&gLock);
    return c;
}
