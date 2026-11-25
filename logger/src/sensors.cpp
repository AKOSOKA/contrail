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

// A sensor that was mid-transfer when the ESP32 reset (not power-cycled) can hold SDA low
// and lock the bus. Clocking SCL up to 9 times lets it finish its byte and release SDA.
void Sensors::busClear() {
    pinMode(I2C_SDA, INPUT_PULLUP);
    pinMode(I2C_SCL, INPUT_PULLUP);
    delayMicroseconds(10);
    if (digitalRead(I2C_SDA)) return;
    Serial.println("I2C: SDA held low, clocking the bus free");
    pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
    for (int i = 0; i < 9 && !digitalRead(I2C_SDA); i++) {
        digitalWrite(I2C_SCL, LOW);
        delayMicroseconds(5);
        digitalWrite(I2C_SCL, HIGH);
        delayMicroseconds(5);
    }
    pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);   // STOP: SDA low -> high while SCL high
    digitalWrite(I2C_SDA, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SDA, HIGH);
    delayMicroseconds(5);
    pinMode(I2C_SDA, INPUT_PULLUP);
    pinMode(I2C_SCL, INPUT_PULLUP);
}

void Sensors::begin() {
    busClear();
    Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ);
    Wire.setTimeOut(5);
    scanBus(Serial);
    initImu();
    initHighG();
    initBaro();
    presentAtBoot = (imu.present ? 1 : 0) | (highg.present ? 2 : 0) | (baro.present ? 4 : 0);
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
static const float LSM_GYRO_DPS_PER_LSB = 0.070f;    // 2000 dps on every family member
static const int   LSM_CLIP_COUNTS = 32700;          // at or beyond this the axis is at full scale

// The LSM6 family shares the register map we use (CTRL1/2/3, OUT_TEMP..OUTZ_XL), and
// CTRL1_XL = 0x74 means 833 Hz with FS code 01 everywhere. What code 01 means differs:
// +-32 g on the LSM6DSO32, +-16 g on the others. WHO_AM_I 0x6C is shared by the LSM6DSO32
// and LSM6DSO/DSOX; this board is specified with the DSO32, so 0x6C is taken as +-32 g.
struct LsmChip { uint8_t who; const char *name; uint8_t accFsG; float gPerLsb; float tempLsbPerC; };
static const LsmChip LSM_CHIPS[] = {
    {0x6C, "LSM6DSO32", 32, 0.000976f, 256.0f},
    {0x6A, "LSM6DS3TR-C/DSL", 16, 0.000488f, 256.0f},
    {0x69, "LSM6DS3", 16, 0.000488f, 16.0f},
    {0x6B, "LSM6DSR/ISM330", 16, 0.000488f, 256.0f},
};

bool Sensors::initImu() {
    const uint8_t addrs[] = {0x6A, 0x6B};
    for (int i = 0; i < 2; i++) {
        uint8_t a = addrs[i], id = 0;
        bool acked = false;
        for (int attempt = 0; attempt < 3 && !acked; attempt++) acked = readReg(a, LSM_WHO_AM_I, id);
        int16_t seen = acked ? id : -1;
        if (seen != imuWho[i]) {   // print only when the answer changes, the probe repeats every second
            imuWho[i] = seen;
            if (acked) Serial.printf("IMU probe 0x%02X: WHO_AM_I 0x%02X\n", a, id);
            else Serial.printf("IMU probe 0x%02X: no answer\n", a);
        }
        if (!acked) continue;
        const LsmChip *chip = nullptr;
        for (const LsmChip &c : LSM_CHIPS) if (c.who == id) chip = &c;
        if (!chip) continue;
        writeReg(a, LSM_CTRL3_C, 0x01);           // software reset
        delay(10);
        bool ok = writeReg(a, LSM_CTRL3_C, 0x44)  // BDU + register auto-increment
               && writeReg(a, LSM_CTRL1_XL, 0x74) // 833 Hz, FS code 01 (+-32 g DSO32, +-16 g others)
               && writeReg(a, LSM_CTRL2_G, 0x7C); // 833 Hz, 2000 dps
        uint8_t check = 0;
        if (!ok || !readReg(a, LSM_CTRL1_XL, check) || check != 0x74) {
            Serial.printf("%s at 0x%02X did not take its configuration\n", chip->name, a);
            continue;
        }
        imuName = chip->name;
        imuAccFsG = chip->accFsG;
        imuGyroFsDps = 2000;
        imuGPerLsb_ = chip->gPerLsb;
        imuTempLsbPerC_ = chip->tempLsbPerC;
        imu.addr = a;
        imu.present = true;
        imuWho_ = id;
        Serial.printf("%s found at 0x%02X (+-%u g, 2000 dps)\n", chip->name, a, chip->accFsG);
        imuFifo = imuFifoStart();
        Serial.printf("%s: %s\n", chip->name, imuFifo ? "reading every sample from the FIFO (833 Hz)"
                                                       : "FIFO not used, polling the output registers");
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
    out.tempC = 25.0f + v[0] / imuTempLsbPerC_;
    out.gx = v[1] * LSM_GYRO_DPS_PER_LSB;
    out.gy = v[2] * LSM_GYRO_DPS_PER_LSB;
    out.gz = v[3] * LSM_GYRO_DPS_PER_LSB;
    out.ax = v[4] * imuGPerLsb_;
    out.ay = v[5] * imuGPerLsb_;
    out.az = v[6] * imuGPerLsb_;
    out.gyroClip = abs(v[1]) >= LSM_CLIP_COUNTS || abs(v[2]) >= LSM_CLIP_COUNTS || abs(v[3]) >= LSM_CLIP_COUNTS;
    out.accClip = abs(v[4]) >= LSM_CLIP_COUNTS || abs(v[5]) >= LSM_CLIP_COUNTS || abs(v[6]) >= LSM_CLIP_COUNTS;
    imuTempC_ = out.tempC;
    markOk(imu);
    return true;
}

// ---- LSM6DS3 / LSM6DS3TR-C FIFO (register map shared by WHO_AM_I 0x69 and 0x6A) ----
// Gyro and accel both at 833 Hz with no decimation: the FIFO holds repeating 6-word
// patterns, gyro X Y Z then accel X Y Z. Other family members (DSO32, DSR) have a
// different, tagged FIFO and are polled.
#define LSM_FIFO_CTRL1   0x06
#define LSM_FIFO_CTRL2   0x07
#define LSM_FIFO_CTRL3   0x08
#define LSM_FIFO_CTRL4   0x09
#define LSM_FIFO_CTRL5   0x0A
#define LSM_FIFO_STATUS1 0x3A
#define LSM_FIFO_DATA    0x3E
#define LSM_OUTX_L_XL    0x28
static const uint8_t LSM_FIFO_CONT_833 = (0x7 << 3) | 0x6;   // ODR_FIFO 833 Hz, continuous mode
static const int LSM_FIFO_BATCH = 8;                          // samples per I2C read (96 bytes)

void Sensors::imuFifoReset() {
    writeReg(imu.addr, LSM_FIFO_CTRL5, 0x00);   // bypass: empties the FIFO
    writeReg(imu.addr, LSM_FIFO_CTRL5, LSM_FIFO_CONT_833);
    imuFifoResets++;
}

bool Sensors::imuFifoStart() {
    if (imuWho_ != 0x69 && imuWho_ != 0x6A) return false;
    uint8_t a = imu.addr;
    bool ok = writeReg(a, LSM_FIFO_CTRL5, 0x00) && writeReg(a, LSM_FIFO_CTRL1, 0x00) && writeReg(a, LSM_FIFO_CTRL2, 0x00) &&
              writeReg(a, LSM_FIFO_CTRL3, (1 << 3) | 1)   // gyro and accel in the FIFO, no decimation
              && writeReg(a, LSM_FIFO_CTRL4, 0x00) && writeReg(a, LSM_FIFO_CTRL5, LSM_FIFO_CONT_833);
    if (!ok) return false;
    // Self-test: FIFO samples must agree with the output registers. A wrong word order or a
    // burst read that does not wrap on this chip shows up as garbage here, and we poll instead.
    delay(30);
    imuFifo = true;
    ImuRaw f[LSM_FIFO_BATCH];
    int n = readImuBatch(f, LSM_FIFO_BATCH);
    ImuRaw d;
    bool direct = readImu(d);
    imuFifo = false;
    if (n < 4 || !direct) {
        writeReg(a, LSM_FIFO_CTRL5, 0x00);
        return false;
    }
    float ma[3] = {0, 0, 0}, mg[3] = {0, 0, 0};
    for (int i = 0; i < n; i++) {
        ma[0] += f[i].ax / n; ma[1] += f[i].ay / n; ma[2] += f[i].az / n;
        mg[0] += f[i].gx / n; mg[1] += f[i].gy / n; mg[2] += f[i].gz / n;
    }
    float da = fabsf(ma[0] - d.ax) + fabsf(ma[1] - d.ay) + fabsf(ma[2] - d.az);
    float dg = fabsf(mg[0] - d.gx) + fabsf(mg[1] - d.gy) + fabsf(mg[2] - d.gz);
    float mag = sqrtf(ma[0] * ma[0] + ma[1] * ma[1] + ma[2] * ma[2]);
    if (da > 0.3f || dg > 60.0f || mag < 0.5f || mag > 2.0f) {
        Serial.printf("IMU FIFO self-test failed (accel diff %.3f g, gyro diff %.1f dps, |a| %.2f g)\n", da, dg, mag);
        writeReg(a, LSM_FIFO_CTRL5, 0x00);
        return false;
    }
    imuFifoReset();
    imuFifoResets = 0;
    return true;
}

int Sensors::readImuBatch(ImuRaw *out, int max) {
    if (!imu.present || max <= 0) return 0;
    if (!imuFifo) return readImu(out[0]) ? 1 : 0;
    uint8_t st[4];
    if (!readRegs(imu.addr, LSM_FIFO_STATUS1, st, 4)) { imu.errors++; return 0; }
    uint16_t words = st[0] | ((st[1] & 0x0F) << 8);
    uint16_t pattern = st[2] | ((st[3] & 0x03) << 8);
    if ((st[1] & 0x40) || pattern != 0) {   // overrun, or not at the start of a gyro+accel set
        imuFifoReset();
        return 0;
    }
    // die temperature is not in the FIFO: read it about once a second
    uint32_t now = millis();
    if (now - imuTempMs_ > 1000) {
        uint8_t t[2];
        if (readRegs(imu.addr, LSM_OUT_TEMP, t, 2)) imuTempC_ = 25.0f + (int16_t)(t[0] | (t[1] << 8)) / imuTempLsbPerC_;
        imuTempMs_ = now;
    }
    int avail = words / 6, n = 0;
    while (n < max && n < avail) {
        int chunk = min(min(max - n, avail - n), LSM_FIFO_BATCH);
        uint8_t b[LSM_FIFO_BATCH * 12];
        if (!readRegs(imu.addr, LSM_FIFO_DATA, b, chunk * 12)) { imu.errors++; break; }
        for (int k = 0; k < chunk; k++) {
            int16_t v[6];
            for (int i = 0; i < 6; i++) v[i] = (int16_t)(b[k * 12 + 2 * i] | (b[k * 12 + 2 * i + 1] << 8));
            ImuRaw &o = out[n + k];
            o.gx = v[0] * LSM_GYRO_DPS_PER_LSB;
            o.gy = v[1] * LSM_GYRO_DPS_PER_LSB;
            o.gz = v[2] * LSM_GYRO_DPS_PER_LSB;
            o.ax = v[3] * imuGPerLsb_;
            o.ay = v[4] * imuGPerLsb_;
            o.az = v[5] * imuGPerLsb_;
            o.gyroClip = abs(v[0]) >= LSM_CLIP_COUNTS || abs(v[1]) >= LSM_CLIP_COUNTS || abs(v[2]) >= LSM_CLIP_COUNTS;
            o.accClip = abs(v[3]) >= LSM_CLIP_COUNTS || abs(v[4]) >= LSM_CLIP_COUNTS || abs(v[5]) >= LSM_CLIP_COUNTS;
            o.tempC = imuTempC_;
        }
        n += chunk;
    }
    if (n) markOk(imu);
    return n;
}

void Sensors::scanBus(Print &out) {
    out.print("I2C devices:");
    int n = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) { out.printf(" 0x%02X", a); n++; }
    }
    out.println(n ? "" : " none (check wiring / power)");
    for (int i = 0; i < 2; i++) {
        uint8_t id = 0;
        if (readReg(0x6A + i, LSM_WHO_AM_I, id)) out.printf("  0x%02X WHO_AM_I = 0x%02X\n", 0x6A + i, id);
    }
}

// ---------------------------------------------------------------- ADXL375

#define ADXL_DEVID       0x00
#define ADXL_BW_RATE     0x2C
#define ADXL_POWER_CTL   0x2D
#define ADXL_DATA_FORMAT 0x31
#define ADXL_DATAX0      0x32
static const float ADXL_G_PER_LSB = 0.049f;
static const int   ADXL_CLIP_COUNTS = 4090;     // 13-bit output, +-4096 counts = +-200 g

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
        highgFifo = highgFifoStart();
        Serial.printf("ADXL375: %s\n", highgFifo ? "reading every sample from the FIFO (800 Hz)"
                                                 : "FIFO not used, polling the output registers");
        return true;
    }
    return false;
}

bool Sensors::readHighG(HighGRaw &out) {
    if (!highg.present) return false;
    uint8_t b[6];
    if (!readRegs(highg.addr, ADXL_DATAX0, b, sizeof(b))) { highg.errors++; return false; }
    int16_t x = (int16_t)(b[0] | (b[1] << 8)), y = (int16_t)(b[2] | (b[3] << 8)), z = (int16_t)(b[4] | (b[5] << 8));
    out.ax = x * ADXL_G_PER_LSB;
    out.ay = y * ADXL_G_PER_LSB;
    out.az = z * ADXL_G_PER_LSB;
    out.clip = abs(x) >= ADXL_CLIP_COUNTS || abs(y) >= ADXL_CLIP_COUNTS || abs(z) >= ADXL_CLIP_COUNTS;
    markOk(highg);
    return true;
}

// ADXL375 FIFO in stream mode: holds the last 32 samples. Each 6-byte read of DATAX0..DATAZ1
// pops one; the entry count is in FIFO_STATUS.
#define ADXL_FIFO_CTL    0x38
#define ADXL_FIFO_STATUS 0x39

bool Sensors::highgFifoStart() {
    if (!writeReg(highg.addr, ADXL_FIFO_CTL, 0x80 | 16)) return false;   // stream mode
    delay(15);
    uint8_t st = 0;
    if (!readReg(highg.addr, ADXL_FIFO_STATUS, st)) return false;
    if ((st & 0x3F) == 0) {   // nothing queued after 15 ms at 800 Hz: FIFO not working
        writeReg(highg.addr, ADXL_FIFO_CTL, 0x00);
        return false;
    }
    return true;
}

int Sensors::readHighGBatch(HighGRaw *out, int max) {
    if (!highg.present || max <= 0) return 0;
    if (!highgFifo) return readHighG(out[0]) ? 1 : 0;
    uint8_t st = 0;
    if (!readReg(highg.addr, ADXL_FIFO_STATUS, st)) { highg.errors++; return 0; }
    int avail = st & 0x3F;
    if (avail >= 32) highgFifoResets++;   // full: samples were lost before this read
    int n = 0;
    while (n < max && n < avail) {
        if (!readHighG(out[n])) break;
        n++;
    }
    return n;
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
