// Flight log on the onboard flash (RocketLoggerV2.md 3.6). The SD card is not
// fitted yet, so this is currently the only log: a raw "flightlog" partition
// (see partitions.csv) holding fixed 64-byte binary records, appended through a
// RAM ring buffer by a low-priority writer task so a slow flash write never
// delays a sensor sample. Records are only ever appended into erased flash, so
// nothing is erased in flight; the log is cleared from the WiFi portal or with
// the `erase` serial command.
#pragma once
#include <Arduino.h>
#include <stdint.h>

#define LOG_REC_SIZE 64

enum LogRecType : uint8_t {
    REC_BOOT   = 0x10,   // one per power-up: settings snapshot
    REC_SENSOR = 0x11,   // raw + filtered sensor/estimator sample
    REC_GNSS   = 0x12,   // GNSS fix + quality
    REC_EVENT  = 0x13,   // FSM / pyro event
    REC_CAL    = 0x14,   // calibration result (p0, gyro bias)
    REC_TEXT   = 0x15,   // one line of text: stored calibration, alignment, late sensors
};

struct __attribute__((packed)) LogHeader {
    uint8_t  type;       // LogRecType
    uint8_t  state;      // FlightState at the time
    uint16_t crc;        // CRC-16/CCITT of the 64-byte record with this field zero
    uint32_t t_ms;       // logger millis()
};

struct __attribute__((packed)) SensorRec {
    LogHeader hdr;
    int16_t  acc_mg[3];      // LSM6DSO32 raw (pre-rejection) average, mg
    int16_t  gyro_ddps[3];   // LSM6DSO32 raw average, 0.1 dps
    int16_t  highg_cg[3];    // ADXL375 mean over the interval, bench calibration applied, 0.01 g
                             //   (records with n_imu == 0 predate this: there it is the peak sample)
    float    pressure_pa;    // BMP280 latest raw pressure
    int16_t  temp_cc;        // BMP280 temperature, 0.01 C
    float    baro_h;         // median-filtered baro height AGL (m)
    float    kf_h;           // Kalman height AGL (m)
    float    kf_v;           // Kalman vertical velocity (m/s)
    int16_t  acc_vert_cms2;  // cleaned vertical acceleration fed to the filter, cm/s^2
    int16_t  bias_mms2;      // Kalman accelerometer bias, mm/s^2
    int16_t  q[4];           // attitude quaternion * 32767
    int16_t  tilt_cdeg;      // tilt from vertical, 0.01 deg
    uint8_t  clips;          // IMU samples clipped by the 3-sigma filter in this interval
    uint8_t  flags;          // bit0 baro rejected, bit1 imu ok, bit2 highg ok, bit3 baro ok,
                             // bit4 ADXL375 used by the estimator, bit5 attitude lost
    uint16_t highg_peak_dg;  // largest ADXL375 |a| in the interval, 0.1 g
    uint8_t  n_imu;          // IMU samples averaged into this record (0 = older record format)
    uint8_t  sat;            // bit0 IMU accel at full scale, bit1 gyro at full scale, bit2 ADXL375 at full scale
};

struct __attribute__((packed)) GnssRec {
    LogHeader hdr;
    int32_t  lat_e7, lon_e7;
    int32_t  alt_cm;         // MSL
    uint8_t  fix_quality;    // GGA quality (0 none, 1 GPS, 2 DGPS, 4 RTK fixed, 5 RTK float)
    uint8_t  fix_type;       // GSA (1 none, 2 2D, 3 3D)
    uint8_t  sats;
    uint8_t  valid;          // bit0 location valid
    uint16_t hdop_x100, pdop_x100;
    uint16_t speed_cms;
    uint16_t course_cdeg;
    uint32_t utc_time;       // hhmmsscc
    uint32_t utc_date;       // ddmmyy
    uint8_t  reserved[24];
};

struct __attribute__((packed)) EventRec {
    LogHeader hdr;
    uint8_t  code, a, b, reserved0;
    float    h, v;
    uint8_t  reserved[44];
};

struct __attribute__((packed)) BootRec {
    LogHeader hdr;
    uint32_t boot_count;
    float    freq_mhz;
    uint8_t  telem_hz, link_id, logging, reserved0;
    float    liftoff_g, drogue_delay_s, main_alt_m, drogue_backup_s, main_backup_s;
    uint8_t  cal_lsm, cal_adxl;     // 1 = 6-position calibration applied
    float    boot_temp_c;           // BMP280 at power-on (NAN = no reading)
    float    pad_temp_c;            // air temperature used for the baro height scale
    uint8_t  pad_temp_src;          // PadTempSource
    uint8_t  reset_reason;          // esp_reset_reason() (1 power-on, 3 software, 4 panic, 9 brownout...)
    uint8_t  present_at_boot;       // bit0 IMU, bit1 ADXL375, bit2 BMP280 answered at power-on
    uint8_t  reserved[11];
};

struct __attribute__((packed)) CalRec {
    LogHeader hdr;
    float    p0;
    float    gyro_bias[3];
    float    q[4];
    float    pad_temp_c;            // air temperature used for the baro height scale
    float    baro_scale;            // (pad_temp_c + 273.15) / 288.15
    float    highg_zero[3];         // g added to the ADXL375 by the pad re-zero
    uint8_t  highg_zero_ok;         // 0: refused (offset over 1 g) or no ADXL375
    uint8_t  reserved[3];
};

struct __attribute__((packed)) TextRec {
    LogHeader hdr;
    char     text[56];              // NUL-padded
};

static_assert(sizeof(SensorRec) == LOG_REC_SIZE, "SensorRec size");
static_assert(sizeof(GnssRec) == LOG_REC_SIZE, "GnssRec size");
static_assert(sizeof(EventRec) == LOG_REC_SIZE, "EventRec size");
static_assert(sizeof(BootRec) == LOG_REC_SIZE, "BootRec size");
static_assert(sizeof(CalRec) == LOG_REC_SIZE, "CalRec size");
static_assert(sizeof(TextRec) == LOG_REC_SIZE, "TextRec size");

class FlightLog {
public:
    bool begin();
    // Queue a 64-byte record (fills in the CRC). Safe from any task. False if dropped.
    bool push(void *rec);
    // Writer task body: drains the queue to flash, performs requested erases.
    void writerTick();
    void requestErase() { eraseRequested_ = true; }

    bool ok() const { return ok_; }
    bool full() const { return full_; }
    bool erasing() const { return erasing_; }
    uint32_t usedBytes() const { return head_; }
    uint32_t capacity() const { return size_; }
    uint32_t dropped() const { return dropped_; }
    uint32_t writeErrors() const { return writeErrors_; }
    uint32_t bootCount() const { return bootCount_; }

    // Convert every record to CSV. Returns the number of records written.
    uint32_t exportCsv(Print &out);

private:
    bool slotErased(uint32_t slot);
    bool validRecord(const uint8_t *rec);
    uint32_t findHead();

    const void *part_ = nullptr;      // esp_partition_t*
    uint32_t size_ = 0, head_ = 0;
    bool ok_ = false, full_ = false, erasing_ = false;
    volatile bool eraseRequested_ = false;
    uint32_t dropped_ = 0, writeErrors_ = 0, bootCount_ = 0;

    static const int RING_RECS = 512;            // 32 KB, ~5 s at the flight rate
    uint8_t ring_[RING_RECS][LOG_REC_SIZE];
    volatile int rHead_ = 0, rTail_ = 0;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

uint16_t crc16Ccitt(const uint8_t *data, size_t n, uint16_t crc = 0xFFFF);
