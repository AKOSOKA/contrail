// Register-level drivers for the I2C sensor stack (RocketLoggerV2.md 2.1 / 3.3):
// BMP280 barometer, LSM6DSO32 IMU (+-32 g / 2000 dps; other LSM6 family chips at +-16 g)
// and ADXL375 (+-200 g).
// Each sensor keeps health counters for the screen and the portal (3.3, 3.9).
#pragma once
#include <stdint.h>
#include <Print.h>

struct SensorHealth {
    bool     present = false;
    uint8_t  addr = 0;
    uint32_t reads = 0;
    uint32_t errors = 0;          // NACK / short reads
    uint32_t lastOkMs = 0;        // millis() of the last good read
    uint32_t maxGapUs = 0;        // longest time between good reads (bus saturation check)
    uint32_t lastOkUs = 0;
};

// True if the sensor is present and gave a good read within maxAgeMs of nowMs.
// The sensor task can stamp lastOkMs a little after the caller took nowMs, so the
// difference is taken as signed: a read that is newer than nowMs counts as fresh
// instead of wrapping to ~49 days old.
inline bool sensorFresh(const SensorHealth &h, uint32_t nowMs, uint32_t maxAgeMs = 500) {
    return h.present && (int32_t)(nowMs - h.lastOkMs) < (int32_t)maxAgeMs;
}

struct ImuRaw   { float ax, ay, az; float gx, gy, gz; float tempC; bool accClip, gyroClip; };  // g, dps
struct HighGRaw { float ax, ay, az; bool clip; };                                              // g
struct BaroRaw  { float pressurePa; float tempC; };

class Sensors {
public:
    void begin();
    // Re-probe anything missing (call about once a second, not in flight-critical paths).
    void reprobe();

    bool readImu(ImuRaw &out);        // output registers, one sample
    bool readHighG(HighGRaw &out);

    // Every sample since the last call (FIFO), or one polled sample if the FIFO is off.
    // Returns how many were written to out (0..max). Samples are oldest first.
    int readImuBatch(ImuRaw *out, int max);
    int readHighGBatch(HighGRaw *out, int max);

    bool imuFifo = false, highgFifo = false;   // FIFO in use (false: polling the output registers)
    uint32_t imuFifoResets = 0, highgFifoResets = 0;   // overruns / misalignments recovered
    uint8_t  presentAtBoot = 0;   // bit0 IMU, bit1 ADXL375, bit2 BMP280 found by begin()
    bool readBaro(BaroRaw &out);

    // Print every I2C address that answers plus the LSM6 WHO_AM_I (boot and the `i2c` command).
    void scanBus(Print &out);

    SensorHealth imu, highg, baro;
    const char *imuName = "LSM6DSO32";
    uint8_t  imuAccFsG = 32;        // range the detected IMU runs at
    uint16_t imuGyroFsDps = 2000;
    int16_t  imuWho[2] = {-2, -2};  // last WHO_AM_I seen at 0x6A / 0x6B, -1 = no answer

private:
    bool initImu();
    bool initHighG();
    bool imuFifoStart();
    void imuFifoReset();
    bool highgFifoStart();
    void busClear();
    bool initBaro();
    void markOk(SensorHealth &h);

    float imuGPerLsb_ = 0.000976f;
    float imuTempLsbPerC_ = 256.0f;
    uint8_t imuWho_ = 0;
    float imuTempC_ = 25.0f;
    uint32_t imuTempMs_ = 0;

    // BMP280 trimming
    uint16_t T1_ = 0, P1_ = 0;
    int16_t T2_ = 0, T3_ = 0, P2_ = 0, P3_ = 0, P4_ = 0, P5_ = 0, P6_ = 0, P7_ = 0, P8_ = 0, P9_ = 0;
};
