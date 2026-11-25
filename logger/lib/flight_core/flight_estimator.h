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

// One IMU sample with the high-g accelerometer alongside (all calibrated, IMU frame).
struct ImuInput {
    float acc[3];          // IMU accelerometer, g (calibrated)
    float gyro[3];         // dps, stored bias removed (the estimator removes what is left)
    bool  accClip;         // any raw IMU accel axis at full scale: acc is not trustworthy
    bool  gyroClip;        // any raw gyro axis at full scale
    bool  highgValid;      // highg holds a fresh ADXL375 reading
    bool  highgClip;       // any raw ADXL375 axis at full scale
    float highg[3];        // ADXL375, g, bench calibration applied (the pad re-zero is added here)
};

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
    float    tilt_deg = 0;            // angle of the nose axis from vertical
    float    max_h = 0;               // highest Kalman height since liftoff
    float    max_v = 0;               // highest Kalman velocity since liftoff
    bool     still = false;           // IMU currently motionless
    bool     baro_rejected = false;   // last baro sample failed the 3-sigma gate
    float    cal_progress = 0;        // 0..1 while calibrating
    uint32_t imu_clips = 0;           // IMU samples clipped by the 3-sigma filter (cumulative)
    uint32_t baro_rejects = 0;        // baro samples rejected by the 3-sigma gate (cumulative)
    float    gyro_bias[3] = {0, 0, 0};// dps, from the calibration window
    uint8_t  pyro_fired = 0;          // bit0 drogue, bit1 main, bit2 drogue backup, bit3 main backup
    float    highg_zero[3] = {0, 0, 0};// g added to the ADXL375 so it agrees with the IMU on the pad
    bool     highg_zero_ok = false;   // pad re-zero done (false: implausible offset, or no ADXL375)
    bool     fused = false;           // last sample used the ADXL375 (IMU above its range)
    bool     att_lost = false;        // attitude no longer trusted (gyro clipped or tumbling in flight)
    bool     roll_clip = false;       // roll gyro clipped at some point in flight (attitude kept)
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
    float    fuseLoG = 12.0f;         // above this |a| the ADXL375 is blended in...
    float    fuseHiG = 14.0f;         // ...and above this (or IMU clipped) it is used alone
    float    lostRatePerpDps = 1500;  // pitch/yaw rate that counts as tumbling (attitude lost)
    float    lostTiltDeg = 120;       // nose this far from vertical in flight = tumbling
    float    gyroTrackTauS = 30;      // gyro bias tracking on the pad (Ready, still)
    float    highgTrackTauS = 30;     // ADXL375 re-zero tracking on the pad
    float    highgZeroMaxG = 1.0f;    // pad re-zero refused beyond this per axis (sensor fault)
    float    lostApogeeG = 0.6f;      // after a tumble: apogee = specific force below this (no drag)...
    uint32_t lostApogeeHoldMs = 300;  // ...held this long, at least lostApogeeAfterMs after the loss
    uint32_t lostApogeeAfterMs = 1000;
    float    baroLagS = 0.65f;        // delay of the barometer's IIR + median filtering (s)

    void begin(const FlightConfig &cfg, EventFn fn, void *ctx);
    void setConfig(const FlightConfig &cfg) { cfg_ = cfg; }
    const FlightConfig &config() const { return cfg_; }

    // accG: calibrated accelerometer (g), gyroDps: raw gyro (dps, bias removed here).
    void updateImu(uint32_t t_ms, float dt, const float accG[3], const float gyroDps[3]);
    // Same, with clip flags and the ADXL375 for fusion above the IMU's range.
    void updateImu(uint32_t t_ms, float dt, const ImuInput &in);

    // Nose direction in the IMU frame (unit vector, normalised here). Used for tilt,
    // tumble detection and attitude-free boost. Default -Y (the current board).
    void setNoseAxis(const float n[3]);
    const float *noseAxis() const { return nose_; }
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
    float nose_[3] = {0, -1, 0};
    float lostTiltCos_ = 1;           // cos(tilt) when the attitude was lost (attitude-free boost)
    uint32_t lostMs_ = 0, lowDragSince_ = 0;
    float fLp_ = 1;                   // low-passed specific-force magnitude (g), for the tumble apogee
    // pad tracking guard: gravity direction must not turn (slow rotation passes the spread test)
    float dirFast_[3] = {0, 0, 0}, dirRef_[3] = {0, 0, 0};
    uint32_t dirRefMs_ = 0;
    bool dirSteady_ = false;
    float lastAccNorm_ = 1;

    // calibration window
    uint32_t calStart_ = 0;
    double calGyro_[3], calAcc_[3], calHg_[3], calP_;
    uint32_t calN_ = 0, calPN_ = 0, calHgN_ = 0;

    // FSM timers (0 = not running)
    uint32_t liftoffCand_ = 0, burnoutCand_ = 0, apogeeCand_ = 0;
    uint32_t apogee_ms_ = 0, stillSince_ = 0, slowSince_ = 0;
    int baroRejectRun_ = 0;
    float padTempC_ = 15.0f, baroScale_ = 1.0f;
    bool haveBaro_ = false;
    uint32_t lastBaroMs_ = 0;
};
