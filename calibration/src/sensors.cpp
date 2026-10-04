#include "sensors.h"
#include <Wire.h>
#include <math.h>

I2CStats i2cStats;

void i2cBegin() {
    Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ);
    Wire.setTimeOut(20);
}

void i2cResetStats() { memset(&i2cStats, 0, sizeof(i2cStats)); }

static bool noteResult(uint8_t err) {
    i2cStats.transactions++;
    if (err) {
        i2cStats.errors++;
        i2cStats.lastError = err;
    }
    return err == 0;
}

bool i2cProbe(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return noteResult(Wire.endTransmission());
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    uint8_t err = Wire.endTransmission(false);
    if (err) return noteResult(err);
    if (Wire.requestFrom(addr, (uint8_t)n) != n) return noteResult(5);
    for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
    return noteResult(0);
}

static uint8_t read8(uint8_t addr, uint8_t reg) {
    uint8_t v = 0;
    i2cRead(addr, reg, &v, 1);
    return v;
}

static int16_t le16(const uint8_t *b) { return (int16_t)(b[0] | (b[1] << 8)); }

// ---------------- LSM6DSO32 ----------------
#define LSM_WHO_AM_I  0x0F
#define LSM_CTRL1_XL  0x10
#define LSM_CTRL2_G   0x11
#define LSM_CTRL3_C   0x12
#define LSM_STATUS    0x1E
#define LSM_OUT_TEMP  0x20

// ODR code shared by accel and gyro (CTRL1_XL / CTRL2_G bits 7:4)
static uint8_t lsmOdrCode(uint16_t hz) {
    if (hz <= 13) return 0x1;
    if (hz <= 26) return 0x2;
    if (hz <= 52) return 0x3;
    if (hz <= 104) return 0x4;
    if (hz <= 208) return 0x5;
    if (hz <= 416) return 0x6;
    if (hz <= 833) return 0x7;
    if (hz <= 1660) return 0x8;
    if (hz <= 3330) return 0x9;
    return 0xA;
}

uint8_t lsmWhoAmI(uint8_t a) { return read8(a, LSM_WHO_AM_I); }

// WHO_AM_I values of the ST 6-axis IMUs that share this register map.
// 0x6C: LSM6DSO32 (also LSM6DSO / DSOX). 0x69: LSM6DS3. 0x6A: LSM6DS3TR-C / LSM6DSL.
// The LSM6DS3 family encodes the accel range differently and tops out at +-16 g.
static bool lsmKnownId(uint8_t id) { return id == 0x6C || id == 0x69 || id == 0x6A; }

bool Lsm6dso32::begin(uint8_t fsG, uint16_t fsDps, uint16_t odrHz) {
    addr = 0;
    for (uint8_t a : {0x6A, 0x6B}) {
        if (!i2cProbe(a)) continue;
        uint8_t id = lsmWhoAmI(a);
        if (lsmKnownId(id)) { addr = a; whoAmI = id; }
    }
    if (!addr) return false;

    uint8_t fsBits;
    if (isDso32()) {
        switch (fsG) {
            case 4:  fsBits = 0; accLsbG = 0.000122f; break;
            case 8:  fsBits = 2; accLsbG = 0.000244f; break;
            case 16: fsBits = 3; accLsbG = 0.000488f; break;
            default: fsG = 32; fsBits = 1; accLsbG = 0.000976f; break;
        }
    } else {
        switch (fsG) {                            // LSM6DS3 family: 00=2g 01=16g 10=4g 11=8g
            case 4:  fsBits = 2; accLsbG = 0.000122f; break;
            case 8:  fsBits = 3; accLsbG = 0.000244f; break;
            default: fsG = 16; fsBits = 1; accLsbG = 0.000488f; break;   // no 32 g range on these
        }
    }
    uint8_t gBits;
    switch (fsDps) {
        case 250:  gBits = 0; gyroLsbDps = 0.00875f; break;
        case 500:  gBits = 1; gyroLsbDps = 0.0175f; break;
        case 1000: gBits = 2; gyroLsbDps = 0.035f; break;
        default:   fsDps = 2000; gBits = 3; gyroLsbDps = 0.070f; break;
    }
    accFsG = fsG;
    gyroFsDps = fsDps;

    i2cWrite8(addr, LSM_CTRL3_C, 0x01);           // software reset
    delay(20);
    i2cWrite8(addr, LSM_CTRL3_C, 0x44);           // BDU + auto-increment
    ctrl1 = fsBits << 2;
    ctrl2 = gBits << 2;
    return setOdr(odrHz);
}

bool Lsm6dso32::setOdr(uint16_t odrHz) {
    uint8_t code = lsmOdrCode(odrHz) << 4;
    bool ok = i2cWrite8(addr, LSM_CTRL1_XL, ctrl1 | code) && i2cWrite8(addr, LSM_CTRL2_G, ctrl2 | code);
    delay(100);                                   // let the first samples settle
    return ok;
}

bool Lsm6dso32::dataReady() { return (read8(addr, LSM_STATUS) & 0x03) == 0x03; }

bool Lsm6dso32::read(LsmSample &s) {
    uint8_t b[14];                                // temp, gyro xyz, accel xyz
    if (!i2cRead(addr, LSM_OUT_TEMP, b, sizeof(b))) return false;
    s.temp_c = 25.0f + le16(b) / (whoAmI == 0x69 ? 16.0f : 256.0f);
    for (int i = 0; i < 3; i++) {
        s.gyro[i] = le16(b + 2 + 2 * i) * gyroLsbDps;
        s.acc[i] = le16(b + 8 + 2 * i) * accLsbG;
    }
    return true;
}

// ---------------- ADXL375 ----------------
#define ADXL_DEVID       0x00
#define ADXL_OFSX        0x1E
#define ADXL_BW_RATE     0x2C
#define ADXL_POWER_CTL   0x2D
#define ADXL_DATA_FORMAT 0x31
#define ADXL_DATAX0      0x32
#define ADXL_LSB_G       0.049f

bool Adxl375::begin(uint16_t odrHz) {
    addr = 0;
    for (uint8_t a : {0x53, 0x1D})
        if (i2cProbe(a) && read8(a, ADXL_DEVID) == 0xE5) addr = a;
    if (!addr) return false;
    i2cWrite8(addr, ADXL_POWER_CTL, 0x00);        // standby while configuring
    for (uint8_t r = 0; r < 3; r++) i2cWrite8(addr, ADXL_OFSX + r, 0);   // no on-chip offset, we want raw
    i2cWrite8(addr, ADXL_DATA_FORMAT, 0x0B);      // range bits must be 11 on the ADXL375
    setOdr(odrHz);
    return i2cWrite8(addr, ADXL_POWER_CTL, 0x08); // measure
}

bool Adxl375::setOdr(uint16_t hz) {
    uint8_t code = 0x0A;                          // 100 Hz
    if (hz > 1600) code = 0x0F;
    else if (hz > 800) code = 0x0E;
    else if (hz > 400) code = 0x0D;
    else if (hz > 200) code = 0x0C;
    else if (hz > 100) code = 0x0B;
    return i2cWrite8(addr, ADXL_BW_RATE, code);
}

bool Adxl375::read(float acc[3]) {
    uint8_t b[6];
    if (!i2cRead(addr, ADXL_DATAX0, b, sizeof(b))) return false;
    for (int i = 0; i < 3; i++) acc[i] = le16(b + 2 * i) * ADXL_LSB_G;
    return true;
}

// ---------------- BMP280 ----------------
bool Bmp280::begin() {
    addr = 0;
    for (uint8_t a : {0x76, 0x77}) {
        if (!i2cProbe(a)) continue;
        uint8_t id = read8(a, 0xD0);
        if (id == 0x58 || id == 0x60) { addr = a; chipId = id; }
    }
    if (!addr) return false;
    i2cWrite8(addr, 0xE0, 0xB6);                  // soft reset
    delay(10);
    uint8_t c[24];
    if (!i2cRead(addr, 0x88, c, sizeof(c))) return false;
    T1 = (uint16_t)le16(c);      T2 = le16(c + 2);  T3 = le16(c + 4);
    P1 = (uint16_t)le16(c + 6);  P2 = le16(c + 8);  P3 = le16(c + 10); P4 = le16(c + 12);
    P5 = le16(c + 14); P6 = le16(c + 16); P7 = le16(c + 18); P8 = le16(c + 20); P9 = le16(c + 22);
    i2cWrite8(addr, 0xF5, 0x10);                  // standby 0.5 ms, IIR filter coefficient 16
    return i2cWrite8(addr, 0xF4, 0x57);           // temp x2, pressure x16, normal mode
}

// Bosch datasheet floating-point compensation
bool Bmp280::read(float &pressurePa, float &tempC) {
    uint8_t b[6];
    if (!i2cRead(addr, 0xF7, b, sizeof(b))) return false;
    int32_t adcP = ((int32_t)b[0] << 12) | ((int32_t)b[1] << 4) | (b[2] >> 4);
    int32_t adcT = ((int32_t)b[3] << 12) | ((int32_t)b[4] << 4) | (b[5] >> 4);

    double v1 = (adcT / 16384.0 - T1 / 1024.0) * T2;
    double v2 = (adcT / 131072.0 - T1 / 8192.0) * (adcT / 131072.0 - T1 / 8192.0) * T3;
    double tFine = v1 + v2;
    tempC = tFine / 5120.0;

    v1 = tFine / 2.0 - 64000.0;
    v2 = v1 * v1 * P6 / 32768.0;
    v2 = v2 + v1 * P5 * 2.0;
    v2 = v2 / 4.0 + P4 * 65536.0;
    v1 = (P3 * v1 * v1 / 524288.0 + P2 * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * P1;
    if (v1 == 0) return false;
    double p = 1048576.0 - adcP;
    p = (p - v2 / 4096.0) * 6250.0 / v1;
    v1 = P9 * p * p / 2147483648.0;
    v2 = p * P8 / 32768.0;
    pressurePa = p + (v1 + v2 + P7) / 16.0;
    return true;
}

float pressureToAltitude(float p, float p0) {
    return 44330.0f * (1.0f - powf(p / p0, 0.1903f));
}
