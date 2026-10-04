// IMU calibration record shared between the calibration firmware and the flight logger.
// Stored in ESP32 NVS (Preferences), so it survives reflashing the logger firmware
// as long as the flash isn't fully erased.
//
// Units: accelerometer values in g, gyro in deg/s. "Raw" means the sensor's counts
// multiplied by its nominal datasheet sensitivity at the stored full-scale range, so the
// flight code can use this no matter which driver library it reads the sensors with,
// provided it runs the sensor at the same full-scale range (check the *_fs fields).
//
//   accel_cal = M * accel_raw + b        (M row-major 3x3, b 3x1; fixes bias, scale and axis skew)
//   gyro_cal  = gyro_raw - gyro_bias
//
// To use from the logger: add "-I ../calibration/include" to build_flags, then
//   CalData cal; if (calLoad(cal)) { ... calApplyAccel(cal.lsm_acc, raw, out); ... }
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <string.h>

#define CAL_NVS_NAMESPACE "rlcal"
#define CAL_NVS_KEY       "data"
#define CAL_MAGIC         0x524C4341u   // "RLCA"
#define CAL_VERSION       1

struct AccelCal {
    uint8_t valid;       // 1 once a 6-position fit has been saved
    float   M[9];        // row-major scale / cross-axis matrix
    float   b[3];        // offset, g
    float   rms_err_g;   // fit residual: RMS of (|calibrated| - 1 g) over the 6 positions
};

struct CalData {
    uint32_t magic;
    uint16_t version;

    // LSM6DSO32 settings the calibration was taken at
    uint8_t  lsm_acc_fs_g;      // 4, 8, 16 or 32
    uint16_t lsm_gyro_fs_dps;   // 250, 500, 1000 or 2000

    AccelCal lsm_acc;           // LSM6DSO32 accelerometer
    AccelCal adxl;              // ADXL375 high-g accelerometer (fixed +-200 g range)

    uint8_t  gyro_valid;
    float    gyro_bias_dps[3];
    float    gyro_noise_dps[3]; // standard deviation seen during the bias capture
    float    gyro_temp_c;       // LSM6DSO32 die temperature during the bias capture
};

static inline void calIdentity(AccelCal &a) {
    memset(&a, 0, sizeof(a));
    a.M[0] = a.M[4] = a.M[8] = 1.0f;
}

static inline void calDefaults(CalData &c) {
    memset(&c, 0, sizeof(c));
    c.magic = CAL_MAGIC;
    c.version = CAL_VERSION;
    c.lsm_acc_fs_g = 32;
    c.lsm_gyro_fs_dps = 2000;
    calIdentity(c.lsm_acc);
    calIdentity(c.adxl);
}

// Returns true if a valid record was found; otherwise fills identity defaults and returns false.
static inline bool calLoad(CalData &c) {
    Preferences p;
    bool ok = false;
    if (p.begin(CAL_NVS_NAMESPACE, true)) {
        if (p.getBytesLength(CAL_NVS_KEY) == sizeof(CalData)) {
            p.getBytes(CAL_NVS_KEY, &c, sizeof(CalData));
            ok = c.magic == CAL_MAGIC && c.version == CAL_VERSION;
        }
        p.end();
    }
    if (!ok) calDefaults(c);
    return ok;
}

static inline bool calSave(const CalData &c) {
    Preferences p;
    if (!p.begin(CAL_NVS_NAMESPACE, false)) return false;
    bool ok = p.putBytes(CAL_NVS_KEY, &c, sizeof(CalData)) == sizeof(CalData);
    p.end();
    return ok;
}

static inline bool calErase() {
    Preferences p;
    if (!p.begin(CAL_NVS_NAMESPACE, false)) return false;
    bool ok = p.remove(CAL_NVS_KEY);
    p.end();
    return ok;
}

static inline void calApplyAccel(const AccelCal &a, const float raw[3], float out[3]) {
    for (int i = 0; i < 3; i++)
        out[i] = a.M[i * 3 + 0] * raw[0] + a.M[i * 3 + 1] * raw[1] + a.M[i * 3 + 2] * raw[2] + a.b[i];
}

static inline void calApplyGyro(const CalData &c, const float raw[3], float out[3]) {
    for (int i = 0; i < 3; i++) out[i] = raw[i] - (c.gyro_valid ? c.gyro_bias_dps[i] : 0.0f);
}
