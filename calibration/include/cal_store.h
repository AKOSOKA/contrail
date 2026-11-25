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
//   For the ADXL375, M and b also include the scale match against the LSM6DSO32 when adxl_scale_valid.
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
#define CAL_VERSION       2   // 2: added ADXL375 scale-match fields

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

    // ADXL375 scale matched against the LSM6DSO32 under motion ("adxlscale" command).
    // Already folded into adxl.M / adxl.b, kept here as a record. Cleared when accel6 re-fits the ADXL375.
    uint8_t  adxl_scale_valid;
    float    adxl_scale[3];     // per-axis factor applied on top of the 6-position fit
    float    adxl_scale_rms;    // RMS relative |a| mismatch vs the LSM6DSO32 after the fit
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

// ---------------------------------------------------------------- airframe alignment
// Where the airframe's nose axis points in the IMU's (calibrated) frame, measured by the
// calibration firmware's `align` command with the assembled rocket rolled on a flat surface.
// Stored under its own NVS key so adding it did not change CalData or CAL_VERSION.
#define ALIGN_NVS_KEY  "align"
#define ALIGN_MAGIC    0x524C414Cu   // "RLAL"
#define ALIGN_VERSION  1

struct AlignCal {
    uint32_t magic;
    uint16_t version;
    uint8_t  valid;
    uint8_t  positions;   // roll positions used in the fit
    float    nose[3];     // unit vector, nose direction in the IMU frame
    float    mark[3];     // unit vector, the airframe reference mark (perpendicular to nose)
    float    rms_deg;     // how far the captures sat from one plane (fit quality)
    float    slope_deg;   // surface slope along the rocket during the captures (removed by the fit)
};

static inline void alignDefaults(AlignCal &a) {
    memset(&a, 0, sizeof(a));
    a.magic = ALIGN_MAGIC;
    a.version = ALIGN_VERSION;
}

static inline bool alignLoad(AlignCal &a) {
    Preferences p;
    bool ok = false;
    if (p.begin(CAL_NVS_NAMESPACE, true)) {
        if (p.getBytesLength(ALIGN_NVS_KEY) == sizeof(AlignCal)) {
            p.getBytes(ALIGN_NVS_KEY, &a, sizeof(AlignCal));
            ok = a.magic == ALIGN_MAGIC && a.version == ALIGN_VERSION && a.valid;
        }
        p.end();
    }
    if (!ok) alignDefaults(a);
    return ok;
}

static inline bool alignSave(const AlignCal &a) {
    Preferences p;
    if (!p.begin(CAL_NVS_NAMESPACE, false)) return false;
    bool ok = p.putBytes(ALIGN_NVS_KEY, &a, sizeof(AlignCal)) == sizeof(AlignCal);
    p.end();
    return ok;
}

static inline bool alignErase() {
    Preferences p;
    if (!p.begin(CAL_NVS_NAMESPACE, false)) return false;
    bool ok = p.remove(ALIGN_NVS_KEY);
    p.end();
    return ok;
}

static inline void calApplyGyro(const CalData &c, const float raw[3], float out[3]) {
    for (int i = 0; i < 3; i++) out[i] = raw[i] - (c.gyro_valid ? c.gyro_bias_dps[i] : 0.0f);
}
