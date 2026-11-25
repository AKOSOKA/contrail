// Shared flight types. Plain C++ (no Arduino) so the whole estimator can be
// compiled and exercised on a PC by logger/sim/flight_sim.cpp.
#pragma once
#include <stdint.h>

// CATS Vega-style flight phases (RocketLoggerV2.md section 3.1).
// The numeric values go into the log and the LoRa packet - append only.
enum FlightState : uint8_t {
    STATE_CALIBRATION = 0,
    STATE_READY       = 1,
    STATE_BOOST       = 2,
    STATE_COAST       = 3,
    STATE_APOGEE      = 4,   // apogee detected, waiting out the drogue delay
    STATE_DROGUE      = 5,
    STATE_MAIN        = 6,
    STATE_TOUCHDOWN   = 7,
    STATE_COUNT
};

static inline const char *flightStateName(uint8_t s) {
    static const char *names[] = {"CALIB", "READY", "BOOST", "COAST", "APOGEE", "DROGUE", "MAIN", "LANDED"};
    return s < STATE_COUNT ? names[s] : "?";
}

// Events written to the flight log. Pyro events are logged only, never transmitted.
enum FlightEventCode : uint8_t {
    EVT_STATE_CHANGE        = 1,   // a = new state, b = old state
    EVT_LIFTOFF             = 2,
    EVT_APOGEE              = 3,
    EVT_PYRO_DROGUE         = 4,   // apogee + drogue delay
    EVT_PYRO_MAIN           = 5,   // main altitude reached while descending
    EVT_PYRO_DROGUE_BACKUP  = 6,   // launch + drogue backup time
    EVT_PYRO_MAIN_BACKUP    = 7,   // launch + main backup time
    EVT_TOUCHDOWN           = 8,
    EVT_CALIBRATED          = 9,   // calibration window finished (h = p0 in Pa)
    EVT_BARO_FORCED         = 10,  // baro accepted after too many consecutive 3-sigma rejections
    EVT_IMU_LOST            = 11,  // attitude lost in flight (gyro clipped / tumbling): baro-led from here
                                   //   a = reason (1 gyro clipped, 2 tumbling)
};

struct FlightEvent {
    uint32_t t_ms;
    uint8_t  code;      // FlightEventCode
    uint8_t  a, b;      // code-specific small values (states)
    float    h;         // estimated height AGL at the time (m)
    float    v;         // estimated vertical velocity (m/s)
};

// User-tunable flight settings (WiFi portal). Times in seconds, heights in metres.
struct FlightConfig {
    float liftoff_accel_g   = 2.5f;   // specific-force magnitude that counts as liftoff
    float drogue_delay_s    = 0.0f;   // drogue = apogee + this
    float main_alt_m        = 150.0f; // main = this height AGL while descending
    float drogue_backup_s   = 15.0f;  // drogue backup = launch + this (0 = off)
    float main_backup_s     = 60.0f;  // main backup = launch + this (0 = off)
};
