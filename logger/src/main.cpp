// Rocket logger (Heltec Wireless Tracker) - RocketLoggerV2.md architecture.
//
//   core 1  sensorTask (prio 5)  500 Hz IMU/high-g, 25 Hz baro -> FlightEstimator
//                                (3-sigma clipping, attitude, Kalman, FSM, pyro events)
//                                -> flash log records
//   core 1  writerTask (prio 1)  RAM ring -> "flightlog" flash partition
//   core 0  commsTask  (prio 3)  GNSS, LoRa telemetry + ACK link, TFT, WiFi portal
//   loop()                       USB serial console (help / status / dump / erase / recal)

#include <Arduino.h>
#include "app.h"
#include "cal_store.h"
#include "config.h"
#include "display.h"
#include "flight_estimator.h"
#include "flight_log.h"
#include "gnss.h"
#include "packet.h"
#include "portal.h"
#include "sensors.h"
#include "settings.h"
#include "telemetry.h"

AppState app;
portMUX_TYPE gLock = portMUX_INITIALIZER_UNLOCKED;
Sensors sensors;
FlightLog flightLog;
volatile bool reqRecalibrate = false;
volatile bool reqApplySettings = false;

static FlightEstimator est;

// IMU calibration written by the calibration firmware (calibration/, NVS namespace "rlcal").
// The LSM6 part only applies if it was taken at the ranges the detected IMU runs at.
static CalData cal;
static bool haveCal = false;
static bool lsmCalOk = false;

static bool lsmCalMatches() {
    return haveCal && cal.lsm_acc_fs_g == sensors.imuAccFsG && cal.lsm_gyro_fs_dps == sensors.imuGyroFsDps;
}

// ---------------------------------------------------------------- logging policy

// Pad air temperature for the baro height scale: the portal override if set, else the
// BMP280 reading from power-on if it looks like outdoor air, else the standard 15 C.
// The power-on reading is taken once, so a later recal or settings change never picks
// up a board that has since warmed itself or sat in the sun.
static void padTempChoose() {
    float boot, t = 15.0f;
    uint8_t src = PAD_TEMP_DEFAULT;
    portENTER_CRITICAL(&gLock);
    boot = app.bootTempC;
    portEXIT_CRITICAL(&gLock);
    if (!isnan(padTempOverrideC)) {
        t = padTempOverrideC;
        src = PAD_TEMP_PORTAL;
    } else if (!isnan(boot) && boot >= PAD_TEMP_MIN_C && boot <= PAD_TEMP_MAX_C) {
        t = boot;
        src = PAD_TEMP_SENSOR;
    }
    portENTER_CRITICAL(&gLock);
    app.padTempC = t;
    app.padTempSrc = src;
    portEXIT_CRITICAL(&gLock);
}

static float padTempInUse() {
    portENTER_CRITICAL(&gLock);
    float t = app.padTempC;
    portEXIT_CRITICAL(&gLock);
    return t;
}

// First BMP280 temperature after power-on, before the radio, GNSS and CPU warm the board.
static void readBootTemp() {
    BaroRaw b;
    float t = NAN;
    for (int i = 0; i < 5 && isnan(t); i++) {
        delay(50);   // first conversion (temp x2, pressure x16) takes ~45 ms after begin()
        if (sensors.readBaro(b) && b.tempC > -60.0f && b.tempC < 100.0f) t = b.tempC;
    }
    portENTER_CRITICAL(&gLock);
    app.bootTempC = t;
    portEXIT_CRITICAL(&gLock);
    padTempChoose();
    AppState a = appCopy();
    if (isnan(t)) Serial.println("Pad temperature: no BMP280 reading at power-on");
    else Serial.printf("Pad temperature: BMP280 read %.1f C at power-on\n", t);
    Serial.printf("Baro height scale uses %.1f C (%s)\n", a.padTempC, padTempSourceName(a.padTempSrc));
}

static bool loggingWanted() { return settings.logging && flightLog.ok(); }

// Full rate in flight and for LOG_TAIL_MS after touchdown, LOG_PAD_HZ otherwise.
static bool flightRate(const EstimatorSnapshot &s, uint32_t nowMs) {
    if (est.inFlight()) return true;
    return s.state == STATE_TOUCHDOWN && nowMs - s.state_since_ms < LOG_TAIL_MS;
}

static const int PRE_N = PRETRIGGER_MS * LOG_FLIGHT_HZ / 1000;
static SensorRec preRing[PRE_N];
static int preHead = 0, preCount = 0;

static void flushPretrigger() {
    int start = (preHead - preCount + PRE_N) % PRE_N;
    for (int i = 0; i < preCount; i++) flightLog.push(&preRing[(start + i) % PRE_N]);
    preCount = 0;
}

static void fillHeader(LogHeader &h, uint8_t type, uint32_t t, uint8_t state) {
    memset(&h, 0, sizeof(h));
    h.type = type;
    h.t_ms = t;
    h.state = state;
}

// Called from inside est.updateImu()/updateBaro() on the sensor task.
static void onFlightEvent(const FlightEvent &e, void *) {
    if (!loggingWanted()) return;
    if (e.code == EVT_LIFTOFF) flushPretrigger();   // history first, then the event
    EventRec r;
    memset(&r, 0, sizeof(r));
    fillHeader(r.hdr, REC_EVENT, e.t_ms, est.snap().state);
    r.code = e.code;
    r.a = e.a;
    r.b = e.b;
    r.h = e.h;
    r.v = e.v;
    flightLog.push(&r);
    if (e.code == EVT_CALIBRATED) {
        const EstimatorSnapshot &s = est.snap();
        CalRec c;
        memset(&c, 0, sizeof(c));
        fillHeader(c.hdr, REC_CAL, e.t_ms, s.state);
        c.p0 = s.p0;
        for (int i = 0; i < 3; i++) c.gyro_bias[i] = s.gyro_bias[i];
        for (int i = 0; i < 4; i++) c.q[i] = s.q[i];
        c.pad_temp_c = s.pad_temp_c;
        c.baro_scale = s.baro_scale;
        flightLog.push(&c);
    }
}

static void logBoot() {
    BootRec b;
    memset(&b, 0, sizeof(b));
    fillHeader(b.hdr, REC_BOOT, millis(), STATE_CALIBRATION);
    b.boot_count = flightLog.bootCount();
    b.freq_mhz = settings.freq_mhz;
    b.telem_hz = settings.telem_hz;
    b.link_id = linkIdFromPhrase(settings.link_phrase);
    b.logging = settings.logging;
    b.liftoff_g = settings.flight.liftoff_accel_g;
    b.drogue_delay_s = settings.flight.drogue_delay_s;
    b.main_alt_m = settings.flight.main_alt_m;
    b.drogue_backup_s = settings.flight.drogue_backup_s;
    b.main_backup_s = settings.flight.main_backup_s;
    b.cal_lsm = lsmCalOk && cal.lsm_acc.valid;
    b.cal_adxl = cal.adxl.valid;
    AppState a = appCopy();
    b.boot_temp_c = a.bootTempC;
    b.pad_temp_c = a.padTempC;
    b.pad_temp_src = a.padTempSrc;
    flightLog.push(&b);
}

// ---------------------------------------------------------------- sensor task

static int16_t c16(float v) { return (int16_t)constrain(lroundf(v), -32768L, 32767L); }

// Re-evaluated whenever the IMU is (re)detected, since its range depends on the chip found.
static void updateLsmCal() {
    bool ok = lsmCalMatches();
    if (haveCal && sensors.imu.present && !ok)
        Serial.printf("IMU calibration was taken at +-%u g / %u dps, %s runs +-%u g / %u dps: LSM calibration ignored\n",
                      cal.lsm_acc_fs_g, cal.lsm_gyro_fs_dps, sensors.imuName, sensors.imuAccFsG, sensors.imuGyroFsDps);
    lsmCalOk = ok;
    portENTER_CRITICAL(&gLock);
    app.calLsm = ok && cal.lsm_acc.valid;
    app.calGyro = ok && cal.gyro_valid;
    portEXIT_CRITICAL(&gLock);
}

static void sensorTask(void *) {
    est.setPadTempC(padTempInUse());
    est.begin(settings.flight, onFlightEvent, nullptr);

    TickType_t wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / SENSOR_HZ);
    uint32_t tick = 0, lastImuUs = micros(), lastPadLogMs = 0;
    ImuRaw imu = {};
    HighGRaw hg = {};
    BaroRaw baro = {};
    // per-log-interval accumulators
    double sumA[3] = {}, sumG[3] = {};
    int nImu = 0;
    float hgPeakMag = -1, hgPeak[3] = {};
    uint32_t clipsAtLast = 0;

    for (;;) {
        vTaskDelayUntil(&wake, period);
        tick++;
        uint32_t t = millis();

        if (reqApplySettings) {
            reqApplySettings = false;
            est.setConfig(settings.flight);
            padTempChoose();                    // portal override may have changed
            est.setPadTempC(padTempInUse());    // refused in flight (the portal is off then anyway)
        }
        if (reqRecalibrate) {
            reqRecalibrate = false;
            est.recalibrate(t);
        }

        bool hgOk = sensors.readHighG(hg);
        if (hgOk) {
            float in[3] = {hg.ax, hg.ay, hg.az}, c[3] = {hg.ax, hg.ay, hg.az};
            if (cal.adxl.valid) calApplyAccel(cal.adxl, in, c);
            float mag = sqrtf(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
            if (mag > hgPeakMag) { hgPeakMag = mag; memcpy(hgPeak, c, sizeof(hgPeak)); }
            portENTER_CRITICAL(&gLock);
            if (mag > app.highgPeak) app.highgPeak = mag;
            portEXIT_CRITICAL(&gLock);
        }

        bool imuOk = sensors.readImu(imu);
        if (imuOk) {
            uint32_t us = micros();
            float dt = (us - lastImuUs) * 1e-6f;
            lastImuUs = us;
            float in[3] = {imu.ax, imu.ay, imu.az}, acc[3] = {imu.ax, imu.ay, imu.az};
            float gin[3] = {imu.gx, imu.gy, imu.gz}, gyro[3] = {imu.gx, imu.gy, imu.gz};
            if (lsmCalOk) {
                if (cal.lsm_acc.valid) calApplyAccel(cal.lsm_acc, in, acc);
                calApplyGyro(cal, gin, gyro);   // the estimator removes any remaining bias on the pad
            }
            est.updateImu(t, dt, acc, gyro);
            sumA[0] += imu.ax; sumA[1] += imu.ay; sumA[2] += imu.az;
            sumG[0] += imu.gx; sumG[1] += imu.gy; sumG[2] += imu.gz;
            nImu++;
        }

        if (tick % BARO_DIVIDER == 0 && sensors.readBaro(baro)) est.updateBaro(t, baro.pressurePa);

        // 100 Hz: log record + publish state to the other tasks
        if (tick % (SENSOR_HZ / LOG_FLIGHT_HZ) == 0) {
            const EstimatorSnapshot &s = est.snap();
            bool want = loggingWanted();
            if (want && nImu > 0) {
                SensorRec r;
                memset(&r, 0, sizeof(r));
                fillHeader(r.hdr, REC_SENSOR, t, s.state);
                for (int i = 0; i < 3; i++) {
                    r.acc_mg[i] = c16(sumA[i] / nImu * 1000);
                    r.gyro_ddps[i] = c16(sumG[i] / nImu * 10);
                    r.highg_cg[i] = c16(hgPeak[i] * 100);
                }
                r.pressure_pa = baro.pressurePa;
                r.temp_cc = c16(baro.tempC * 100);
                r.baro_h = s.baro_h;
                r.kf_h = s.h;
                r.kf_v = s.v;
                r.acc_vert_cms2 = c16(s.acc_vert * 100);
                r.bias_mms2 = c16(s.bias * 1000);
                for (int i = 0; i < 4; i++) r.q[i] = c16(s.q[i] * 32767);
                r.tilt_cdeg = c16(s.tilt_deg * 100);
                r.clips = (uint8_t)min<uint32_t>(255, s.imu_clips - clipsAtLast);
                r.flags = (s.baro_rejected ? 1 : 0) | (sensors.imu.present ? 2 : 0) | (sensors.highg.present ? 4 : 0) |
                          (sensors.baro.present ? 8 : 0);
                if (flightRate(s, t)) {
                    flightLog.push(&r);
                } else {
                    if (s.state == STATE_READY) {
                        preRing[preHead] = r;
                        preHead = (preHead + 1) % PRE_N;
                        if (preCount < PRE_N) preCount++;
                    }
                    if (t - lastPadLogMs >= 1000 / LOG_PAD_HZ) {
                        lastPadLogMs = t;
                        flightLog.push(&r);
                    }
                }
            }
            clipsAtLast = s.imu_clips;
            sumA[0] = sumA[1] = sumA[2] = sumG[0] = sumG[1] = sumG[2] = 0;
            nImu = 0;
            hgPeakMag = -1;

            portENTER_CRITICAL(&gLock);
            app.snap = s;
            app.imu = imu;
            app.highg = hg;
            app.baro = baro;
            app.hImu = sensors.imu;
            app.hHighg = sensors.highg;
            app.hBaro = sensors.baro;
            app.logging = want;
            portEXIT_CRITICAL(&gLock);
        }

        if (tick % SENSOR_HZ == 0 && !est.inFlight()) {
            bool hadImu = sensors.imu.present;
            sensors.reprobe();
            if (!hadImu && sensors.imu.present) updateLsmCal();
        }
    }
}

static void writerTask(void *) {
    for (;;) {
        flightLog.writerTick();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ---------------------------------------------------------------- comms task

static void logGnss(uint32_t t, const AppState &a) {
    GnssRec g;
    memset(&g, 0, sizeof(g));
    fillHeader(g.hdr, REC_GNSS, t, a.snap.state);
    g.lat_e7 = (int32_t)llround(a.gnss.lat * 1e7);
    g.lon_e7 = (int32_t)llround(a.gnss.lon * 1e7);
    g.alt_cm = (int32_t)lroundf(a.gnss.altM * 100);
    g.fix_quality = a.gnss.fixQuality;
    g.fix_type = a.gnss.fixType;
    g.sats = a.gnss.sats;
    g.valid = a.gnss.fix ? 1 : 0;
    g.hdop_x100 = (uint16_t)lroundf(a.gnss.hdop * 100);
    g.pdop_x100 = (uint16_t)lroundf(a.gnss.pdop * 100);
    g.speed_cms = (uint16_t)lroundf(a.gnss.speedMs * 100);
    g.course_cdeg = (uint16_t)lroundf(a.gnss.courseDeg * 100);
    g.utc_time = a.gnss.utcTime;
    g.utc_date = a.gnss.utcDate;
    flightLog.push(&g);
}

static void commsTask(void *) {
    uint32_t lastScreen = 0, lastBatt = 0, lastGnssLog = 0;
    uint8_t lastState = 0xFF;
    bool stoppedForFlight = false;
    for (;;) {
        uint32_t now = millis();

        if (gnssPoll(now)) {
            AppState a = appCopy();
            bool fast = a.snap.state >= STATE_BOOST && a.snap.state <= STATE_MAIN;
            if (a.logging && (fast || now - lastGnssLog >= 1000)) {
                lastGnssLog = now;
                logGnss(now, a);
            }
        }

        telemetryService(now, settings.telem_hz);

        if (now - lastBatt >= 1000) {
            lastBatt = now;
            float v = analogReadMilliVolts(VBAT_ADC) * VBAT_SCALE / 1000.0f;
            portENTER_CRITICAL(&gLock);
            app.battV = v;
            portEXIT_CRITICAL(&gLock);
        }

        // WiFi off for the flight (CPU, power, RF), back on once landed for log download
        uint8_t st;
        uint32_t since;
        portENTER_CRITICAL(&gLock);
        st = app.snap.state;
        since = app.snap.state_since_ms;
        portEXIT_CRITICAL(&gLock);
        if (st != lastState) {
            Serial.printf("[%lu ms] state %s\n", (unsigned long)now, flightStateName(st));
            lastState = st;
        }
        bool flying = st >= STATE_BOOST && st <= STATE_MAIN;
        if (flying && portalRunning()) {
            portalStop();
            stoppedForFlight = true;
        } else if (stoppedForFlight && st == STATE_TOUCHDOWN && now - since > LOG_TAIL_MS) {
            stoppedForFlight = false;
            portalStart();
        }
        portalService();

        if (now - lastScreen >= SCREEN_INTERVAL_MS) {
            lastScreen = now;
            displayUpdate(now);
        }
        vTaskDelay(1);
    }
}

// ---------------------------------------------------------------- setup / console

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("Rocket logger starting");

    pinMode(VEXT_CTRL, OUTPUT);
    digitalWrite(VEXT_CTRL, HIGH);   // TFT + GNSS power
    pinMode(VBAT_CTRL, OUTPUT);
    digitalWrite(VBAT_CTRL, HIGH);   // battery divider on
    delay(100);

    settingsLoad();
    haveCal = calLoad(cal);
    if (!haveCal) Serial.println("No IMU calibration stored (run the calibration firmware): using nominal sensitivities");
    else Serial.printf("IMU calibration stored (+-%u g / %u dps): LSM accel %s, gyro bias %s, ADXL %s\n", cal.lsm_acc_fs_g,
                       cal.lsm_gyro_fs_dps, cal.lsm_acc.valid ? "yes" : "no", cal.gyro_valid ? "yes" : "no",
                       cal.adxl.valid ? "yes" : "no");
    portENTER_CRITICAL(&gLock);
    app.calAdxl = haveCal && cal.adxl.valid;
    portEXIT_CRITICAL(&gLock);
    displayBegin();
    flightLog.begin();
    sensors.begin();
    readBootTemp();
    updateLsmCal();
    if (loggingWanted()) logBoot();
    gnssBegin();
    telemetryBegin(settings.freq_mhz, linkIdFromPhrase(settings.link_phrase));
    portalStart();

    xTaskCreatePinnedToCore(sensorTask, "sensors", 8192, nullptr, 5, nullptr, 1);
    xTaskCreatePinnedToCore(writerTask, "logwriter", 4096, nullptr, 1, nullptr, 1);
    xTaskCreatePinnedToCore(commsTask, "comms", 8192, nullptr, 3, nullptr, 0);
    Serial.println("Type 'help' for console commands");
}

static String whoText(int16_t w) {
    if (w < 0) return "no answer";
    char b[24];
    snprintf(b, sizeof(b), "WHO_AM_I 0x%02X", w);
    return b;
}

static void printStatus() {
    AppState a = appCopy();
    const EstimatorSnapshot &s = a.snap;
    Serial.printf("state %s  h %.1f m  v %.1f m/s  baro %.1f m  tilt %.1f deg  p0 %.1f Pa\n", flightStateName(s.state), s.h,
                  s.v, s.baro_h, s.tilt_deg, s.p0);
    Serial.printf("pad temp %.1f C (%s), power-on reading %.1f C, baro scale %.4f\n", s.pad_temp_c,
                  padTempSourceName(a.padTempSrc), a.bootTempC, s.baro_scale);
    Serial.printf("gnss %s fix %d sats used %u in view %u hdop %.1f  %.7f %.7f %.1f m AMSL\n",
                  a.gnss.silent ? "NO DATA" : "talking", a.gnss.fix, a.gnss.sats, a.gnss.satsView, a.gnss.hdop, a.gnss.lat,
                  a.gnss.lon, a.gnss.altM);
    Serial.printf("link %s  tx %lu (err %lu)  acks %lu  gs hears %d dBm\n", a.link.up ? "UP" : "DOWN",
                  (unsigned long)a.link.txCount, (unsigned long)a.link.txErrors, (unsigned long)a.link.acks, a.link.gsRssi);
    const SensorHealth *hs[] = {&a.hBaro, &a.hImu, &a.hHighg};
    const char *names[] = {"BMP280", sensors.imuName, "ADXL375"};
    for (int i = 0; i < 3; i++)
        Serial.printf("%-15s %s reads %lu errors %lu max gap %.1f ms\n", names[i], hs[i]->present ? "present" : "MISSING",
                      (unsigned long)hs[i]->reads, (unsigned long)hs[i]->errors, hs[i]->maxGapUs / 1000.0);
    Serial.printf("IMU probe: 0x6A %s, 0x6B %s; running +-%u g / %u dps, calibration %s\n",
                  whoText(sensors.imuWho[0]).c_str(), whoText(sensors.imuWho[1]).c_str(), sensors.imuAccFsG,
                  sensors.imuGyroFsDps, lsmCalOk ? "applied" : "not applied");
    Serial.printf("log %lu/%lu KB  dropped %lu  write errors %lu  battery %.2f V  clips %lu  baro rejects %lu\n",
                  (unsigned long)(flightLog.usedBytes() / 1024), (unsigned long)(flightLog.capacity() / 1024),
                  (unsigned long)flightLog.dropped(), (unsigned long)flightLog.writeErrors(), a.battV,
                  (unsigned long)s.imu_clips, (unsigned long)s.baro_rejects);
}

void loop() {
    static String cmd;
    while (Serial.available()) {
        char c = Serial.read();
        if (c != '\n' && c != '\r') { if (cmd.length() < 32) cmd += c; continue; }
        cmd.trim();
        if (cmd.length() == 0) continue;
        bool flying = est.inFlight();
        if (cmd == "help") {
            Serial.println("status  - sensors, estimator, link, log\n"
                           "dump    - print the flight log as CSV\n"
                           "erase   - erase the flight log\n"
                           "i2c     - scan the sensor bus\n"
                           "recal   - restart pad calibration (keep still 10 s)");
        } else if (cmd == "status") {
            printStatus();
        } else if (cmd == "dump" && !flying) {
            uint32_t n = flightLog.exportCsv(Serial);
            Serial.printf("# %lu records\n", (unsigned long)n);
        } else if (cmd == "i2c" && !flying) {
            sensors.scanBus(Serial);
        } else if (cmd == "erase" && !flying) {
            flightLog.requestErase();
            Serial.println("erasing...");
        } else if (cmd == "recal") {
            reqRecalibrate = true;
        } else {
            Serial.println(flying ? "not available in flight" : "unknown command, try 'help'");
        }
        cmd = "";
    }
    delay(20);
}
