#include "sensors.h"
#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// ---------------------------------------------------------------- I2C helpers

static bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, (uint8_t)n) != n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
}

static bool readReg(uint8_t addr, uint8_t reg, uint8_t &val) { return readRegs(addr, reg, &val, 1); }

void Sensors::markOk(SensorHealth &h) {
    uint32_t us = micros();
    if (h.lastOkUs && us - h.lastOkUs > h.maxGapUs) h.maxGapUs = us - h.lastOkUs;
    h.lastOkUs = us;
    h.lastOkMs = millis();
    h.reads++;
}

void Sensors::begin() {
    Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ);
    Wire.setTimeOut(5);
    initImu();
    initHighG();
    initBaro();
}

void Sensors::reprobe() {
    if (!imu.present) initImu();
    if (!highg.present) initHighG();
    if (!baro.present) initBaro();
}

// ---------------------------------------------------------------- LSM6DSO32

#define LSM_WHO_AM_I  0x0F
#define LSM_CTRL1_XL  0x10
#define LSM_CTRL2_G   0x11
#define LSM_CTRL3_C   0x12
#define LSM_OUT_TEMP  0x20
static const float LSM_ACC_G_PER_LSB = 0.000976f;    // +-32 g
static const float LSM_GYRO_DPS_PER_LSB = 0.070f;    // 2000 dps

bool Sensors::initImu() {
    const uint8_t addrs[] = {0x6A, 0x6B};
    for (uint8_t a : addrs) {
        uint8_t id = 0;
        if (!readReg(a, LSM_WHO_AM_I, id) || id != 0x6C) continue;
        writeReg(a, LSM_CTRL3_C, 0x01);          // software reset
        delay(10);
        bool ok = writeReg(a, LSM_CTRL3_C, 0x44)  // BDU + register auto-increment
               && writeReg(a, LSM_CTRL1_XL, 0x74) // 833 Hz, +-32 g
               && writeReg(a, LSM_CTRL2_G, 0x7C); // 833 Hz, 2000 dps
        if (!ok) continue;
        imu.present = true;
        imu.addr = a;
        Serial.printf("LSM6DSO32 found at 0x%02X\n", a);
        return true;
    }
    return false;
}

bool Sensors::readImu(ImuRaw &out) {
    if (!imu.present) return false;
    uint8_t b[14];
    if (!readRegs(imu.addr, LSM_OUT_TEMP, b, sizeof(b))) { imu.errors++; return false; }
    int16_t v[7];
    for (int i = 0; i < 7; i++) v[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
    out.tempC = 25.0f + v[0] / 256.0f;
    out.gx = v[1] * LSM_GYRO_DPS_PER_LSB;
    out.gy = v[2] * LSM_GYRO_DPS_PER_LSB;
    out.gz = v[3] * LSM_GYRO_DPS_PER_LSB;
    out.ax = v[4] * LSM_ACC_G_PER_LSB;
    out.ay = v[5] * LSM_ACC_G_PER_LSB;
    out.az = v[6] * LSM_ACC_G_PER_LSB;
    markOk(imu);
    return true;
}

// ---------------------------------------------------------------- ADXL375

#define ADXL_DEVID       0x00
#define ADXL_BW_RATE     0x2C
#define ADXL_POWER_CTL   0x2D
#define ADXL_DATA_FORMAT 0x31
#define ADXL_DATAX0      0x32
static const float ADXL_G_PER_LSB = 0.049f;

bool Sensors::initHighG() {
    const uint8_t addrs[] = {0x53, 0x1D};
    for (uint8_t a : addrs) {
        uint8_t id = 0;
        if (!readReg(a, ADXL_DEVID, id) || id != 0xE5) continue;
        bool ok = writeReg(a, ADXL_POWER_CTL, 0x00)     // standby while configuring
               && writeReg(a, ADXL_BW_RATE, 0x0D)       // 800 Hz
               && writeReg(a, ADXL_DATA_FORMAT, 0x0B)   // right-justified, +-200 g
               && writeReg(a, ADXL_POWER_CTL, 0x08);    // measure
        if (!ok) continue;
        highg.present = true;
        highg.addr = a;
        Serial.printf("ADXL375 found at 0x%02X\n", a);
        return true;
    }
    return false;
}

bool Sensors::readHighG(HighGRaw &out) {
    if (!highg.present) return false;
    uint8_t b[6];
    if (!readRegs(highg.addr, ADXL_DATAX0, b, sizeof(b))) { highg.errors++; return false; }
    out.ax = (int16_t)(b[0] | (b[1] << 8)) * ADXL_G_PER_LSB;
    out.ay = (int16_t)(b[2] | (b[3] << 8)) * ADXL_G_PER_LSB;
    out.az = (int16_t)(b[4] | (b[5] << 8)) * ADXL_G_PER_LSB;
    markOk(highg);
    return true;
}

// ---------------------------------------------------------------- BMP280

#define BMP_CALIB   0x88
#define BMP_ID      0xD0
#define BMP_RESET   0xE0
#define BMP_CTRL    0xF4
#define BMP_CONFIG  0xF5
#define BMP_DATA    0xF7

bool Sensors::initBaro() {
    const uint8_t addrs[] = {0x76, 0x77};
    for (uint8_t a : addrs) {
        uint8_t id = 0;
        if (!readReg(a, BMP_ID, id) || (id != 0x58 && id != 0x60)) continue;
        writeReg(a, BMP_RESET, 0xB6);
        delay(5);
        uint8_t c[24];
        if (!readRegs(a, BMP_CALIB, c, sizeof(c))) continue;
        auto u16 = [&](int i) { return (uint16_t)(c[i] | (c[i + 1] << 8)); };
        T1_ = u16(0); T2_ = (int16_t)u16(2); T3_ = (int16_t)u16(4);
        P1_ = u16(6); P2_ = (int16_t)u16(8); P3_ = (int16_t)u16(10); P4_ = (int16_t)u16(12);
        P5_ = (int16_t)u16(14); P6_ = (int16_t)u16(16); P7_ = (int16_t)u16(18); P8_ = (int16_t)u16(20);
        P9_ = (int16_t)u16(22);
        // config first (written while in sleep): standby 0.5 ms, IIR filter x16
        bool ok = writeReg(a, BMP_CONFIG, 0x10)
               && writeReg(a, BMP_CTRL, 0x57);   // temp x2, pressure x16, normal mode
        if (!ok) continue;
        baro.present = true;
        baro.addr = a;
        Serial.printf("BMP280 found at 0x%02X\n", a);
        return true;
    }
    return false;
}

bool Sensors::readBaro(BaroRaw &out) {
    if (!baro.present) return false;
    uint8_t b[6];
    if (!readRegs(baro.addr, BMP_DATA, b, sizeof(b))) { baro.errors++; return false; }
    int32_t adcP = ((int32_t)b[0] << 12) | ((int32_t)b[1] << 4) | (b[2] >> 4);
    int32_t adcT = ((int32_t)b[3] << 12) | ((int32_t)b[4] << 4) | (b[5] >> 4);
    if (adcP == 0x80000) { baro.errors++; return false; }   // no measurement yet

    // Datasheet compensation (BMP280 section 3.11.3)
    int32_t var1 = ((((adcT >> 3) - ((int32_t)T1_ << 1))) * ((int32_t)T2_)) >> 11;
    int32_t var2 = (((((adcT >> 4) - ((int32_t)T1_)) * ((adcT >> 4) - ((int32_t)T1_))) >> 12) * ((int32_t)T3_)) >> 14;
    int32_t tFine = var1 + var2;
    out.tempC = ((tFine * 5 + 128) >> 8) / 100.0f;

    int64_t p1 = ((int64_t)tFine) - 128000;
    int64_t p2 = p1 * p1 * (int64_t)P6_;
    p2 = p2 + ((p1 * (int64_t)P5_) << 17);
    p2 = p2 + (((int64_t)P4_) << 35);
    p1 = ((p1 * p1 * (int64_t)P3_) >> 8) + ((p1 * (int64_t)P2_) << 12);
    p1 = (((((int64_t)1) << 47) + p1)) * ((int64_t)P1_) >> 33;
    if (p1 == 0) { baro.errors++; return false; }
    int64_t p = 1048576 - adcP;
    p = (((p << 31) - p2) * 3125) / p1;
    p1 = (((int64_t)P9_) * (p >> 13) * (p >> 13)) >> 25;
    p2 = (((int64_t)P8_) * p) >> 19;
    p = ((p + p1 + p2) >> 8) + (((int64_t)P7_) << 4);
    out.pressurePa = (uint32_t)p / 256.0f;
    markOk(baro);
    return true;
}
