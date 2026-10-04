// Minimal register-level drivers for the logger's I2C sensors, used only by the calibration
// firmware. They return values in nominal units (g, deg/s, Pa) with no calibration applied.
#pragma once
#include <Arduino.h>

#define I2C_SDA   46
#define I2C_SCL   45
#define I2C_HZ    400000

// I2C error/traffic counters, reset by i2cResetStats()
struct I2CStats {
    uint32_t transactions;
    uint32_t errors;
    uint8_t  lastError;
};
extern I2CStats i2cStats;

void i2cBegin();
void i2cResetStats();
bool i2cProbe(uint8_t addr);
bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t val);
bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n);

// ---- LSM6DSO32 (6-axis IMU); also accepts LSM6DS3-family chips with the same register map ----
uint8_t lsmWhoAmI(uint8_t addr);
struct LsmSample {
    float acc[3];   // g
    float gyro[3];  // deg/s
    float temp_c;
};

class Lsm6dso32 {
public:
    bool begin(uint8_t accFsG, uint16_t gyroFsDps, uint16_t odrHz = 104);
    bool setOdr(uint16_t odrHz);
    bool dataReady();
    bool read(LsmSample &s);
    uint8_t addr = 0;
    uint8_t whoAmI = 0;          // 0x6C LSM6DSO32; 0x69 / 0x6A are LSM6DS3-family chips (max +-16 g)
    bool isDso32() const { return whoAmI == 0x6C; }
    const char *chipName() const { return whoAmI == 0x6C ? "LSM6DSO32" : whoAmI == 0x69 ? "LSM6DS3" : "LSM6DS3TR-C/DSL"; }
    uint8_t accFsG = 32;
    uint16_t gyroFsDps = 2000;
    bool present() const { return addr != 0; }
private:
    float accLsbG = 0, gyroLsbDps = 0;
    uint8_t ctrl1 = 0, ctrl2 = 0;
};

// ---- ADXL375 (+-200 g accelerometer) ----
class Adxl375 {
public:
    bool begin(uint16_t odrHz = 100);
    bool setOdr(uint16_t odrHz);
    bool read(float acc[3]);     // g
    uint8_t addr = 0;
    bool present() const { return addr != 0; }
};

// ---- BMP280 (barometer) ----
class Bmp280 {
public:
    bool begin();
    bool read(float &pressurePa, float &tempC);
    uint8_t addr = 0;
    uint8_t chipId = 0;          // 0x58 = BMP280, 0x60 = BME280 (also works)
    bool present() const { return addr != 0; }
private:
    uint16_t T1, P1;
    int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;
};

// Standard-atmosphere altitude (m) for pressure p relative to reference p0.
float pressureToAltitude(float p, float p0);
