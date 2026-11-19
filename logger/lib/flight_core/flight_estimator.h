// Flight estimator: calibration, outlier rejection, attitude, vertical Kalman
// filter with FSM gain scheduling, flight state machine and (log-only) pyro
// logic. RocketLoggerV2.md sections 3.1, 3.4, 3.5, 3.7 and 5.1.
//
// Hardware-free: the firmware feeds it calibrated sensor samples and gets
// events back through a callback; logger/sim/flight_sim.cpp drives it on a PC.
#pragma once
#include <stdint.h>
#include "filters.h"
#include "flight_types.h"
#include "kalman.h"
#include "madgwick.h"

static const float GRAVITY = 9.80665f;

struct EstimatorSnapshot {
    uint8_t  state = STATE_CALIBRATION;
    uint32_t t_ms = 0;
    uint32_t state_since_ms = 0;
    uint32_t liftoff_ms = 0;          // 0 until liftoff
    float    h = 0, v = 0, bias = 0;  // Kalman height AGL (m), velocity (m/s), accel bias (m/s^2)
    float    acc_vert = 0;            // measured vertical acceleration, gravity removed (m/s^2)
    float    baro_h = 0;              // median-filtered barometric height AGL (m)
    float    p0 = 0;                  // ground reference pressure (Pa), 0 = no baro yet
    float    pad_temp_c = 15;         // air temperature used for the baro height scale (deg C)
    float    baro_scale = 1;          // (pad_temp_c + 273.15) / 288.15, applied to baro height
    float    q[4] = {1, 0, 0, 0};     // attitude quaternion (body -> earth)
    float    tilt_deg = 0;            // angle of the body axis `upAxis` from vertical
    float    max_h = 0;               // highest Kalman height since liftoff
    float    max_v = 0;               // highest Kalman velocity since liftoff
    bool     still = false;           // IMU currently motionless
    bool     baro_rejected = false;   // last baro sample failed the 3-sigma gate
    float    cal_progress = 0;        // 0..1 while calibrating
    uint32_t imu_clips = 0;           // IMU samples clipped by the 3-sigma filter (cumulative)
    uint32_t baro_rejects = 0;        // baro samples rejected by the 3-sigma gate (cumulative)
    float    gyro_bias[3] = {0, 0, 0};// dps, from the calibration window
    uint8_t  pyro_fired = 0;          // bit0 drogue, bit1 main, bit2 drogue backup, bit3 main backup
};

class FlightEstimator {
public:
    typedef void (*EventFn)(const FlightEvent &e, void *ctx);

    // Tunables (not user-facing)
    uint32_t calStillMs = 10000;      // stillness needed to finish calibration / become Ready
    uint32_t liftoffHoldMs = 100;     // liftoff acceleration must be sustained this long
    uint32_t burnoutHoldMs = 50;      // vertical acceleration below zero this long = burnout
    uint32_t apogeeDwellMs = 300;     // Kalman velocity <= 0 this long = apogee
    uint32_t apogeeLockoutMs = 1000;  // no apogee earlier than this after liftoff
    uint32_t touchdownStillMs = 5000; // IMU still this long after apogee = touchdown
    uint32_t touchdownSlowMs = 10000; // or |v| < 1 m/s this long
    int      upAxis = 2;              // body axis pointing at the nose (for tilt only)
    float    baroLagS = 0.65f;        // delay of the barometer's IIR + median filtering (s)

    void begin(const FlightConfig &cfg, EventFn fn, void *ctx);
    void setConfig(const FlightConfig &cfg) { cfg_ = cfg; }
    const FlightConfig &config() const { return cfg_; }

    // accG: calibrated accelerometer (g), gyroDps: raw gyro (dps, bias removed here).
    void updateImu(uint32_t t_ms, float dt, const float accG[3], const float gyroDps[3]);
    // pressurePa: raw barometer pressure.
    void updateBaro(uint32_t t_ms, float pressurePa);

    // Air temperature at the pad (deg C). Barometric height is scaled by T / 288.15 K,
    // since the standard-atmosphere formula assumes 15 C and height per pascal grows
    // with air temperature (about 0.35 % per degree). Clamped to -40..60 C. Refused in
    // flight (returns false); safe to call before begin() or on the pad.
    bool setPadTempC(float c);

    // Back to calibration (only allowed on the ground). Returns false in flight.
    bool recalibrate(uint32_t t_ms);

    const EstimatorSnapshot &snap() const { return s_; }
    // Cleaned (3-sigma clipped) IMU values from the last updateImu(), for logging.
    const float *cleanAcc() const { return cleanAcc_; }
    const float *cleanGyro() const { return cleanGyro_; }
    bool inFlight() const { return s_.state >= STATE_BOOST && s_.state <= STATE_MAIN; }

private:
    void setState(uint8_t st, uint32_t t_ms);
    void emit(uint32_t t_ms, uint8_t code, uint8_t a = 0, uint8_t b = 0);
    void resetCalibration(uint32_t t_ms);
    void finishCalibration(uint32_t t_ms);
    void runFsm(uint32_t t_ms);

    FlightConfig cfg_;
    EventFn fn_ = nullptr;
    void *ctx_ = nullptr;
    EstimatorSnapshot s_;

    AltitudeKF kf_;
    Madgwick att_;
    SpikeClipper<16> clipA_[3], clipG_[3];
    RollingStats<250> stillAcc_, stillGyro_[3];
    MedianFilter<5> baroMed_;
    float cleanAcc_[3] = {0, 0, 1}, cleanGyro_[3] = {0, 0, 0};
    float lastAccNorm_ = 1;

    // calibration window
    uint32_t calStart_ = 0;
    double calGyro_[3], calAcc_[3], calP_;
    uint32_t calN_ = 0, calPN_ = 0;

    // FSM timers (0 = not running)
    uint32_t liftoffCand_ = 0, burnoutCand_ = 0, apogeeCand_ = 0;
    uint32_t apogee_ms_ = 0, stillSince_ = 0, slowSince_ = 0;
    int baroRejectRun_ = 0;
    float padTempC_ = 15.0f, baroScale_ = 1.0f;
    bool haveBaro_ = false;
    uint32_t lastBaroMs_ = 0;
};
