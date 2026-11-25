// Rocket logger calibration and bench-test firmware (Heltec Wireless Tracker).
// Flash this instead of the flight firmware, open a serial monitor at 115200 and type "help".
// Results are saved to NVS (see include/cal_store.h) where the flight firmware can load them.
//
// Implements the non-flight procedures from RocketLoggerV2.md:
//   3.3  I2C bus budget check (measured read times, intervals, errors)
//   3.4  6-position accelerometer calibration (LSM6DSO32 + ADXL375) with stationarity gate,
//        gyro bias capture, barometer ground-pressure / noise / drift bench test
//   8.1-2 static verification of the stored calibration

#include <Arduino.h>
#include <stdarg.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include "sensors.h"
#include "cal_store.h"

// ---- Display (same wiring/setup as logger/src/main.cpp) ----
#define TFT_CS     38
#define TFT_RST    39
#define TFT_DC     40
#define TFT_SCLK   41
#define TFT_MOSI   42
#define TFT_LED_K  21
#define VEXT_CTRL  3
#define TFT_TEAL   ((uint16_t)(((200 >> 3) << 11) | ((204 >> 2) << 5) | (0 >> 3)))
#define TFT_BG     0x0000
#define TFT_COLS   13

class TftPanel : public Adafruit_ST7735 {
public:
    using Adafruit_ST7735::Adafruit_ST7735;
    using Adafruit_ST77xx::setColRowStart;
};
SPIClass tftSPI(HSPI);
TftPanel tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);

// ---- Procedure tuning ----
static const uint16_t SAMPLE_HZ        = 104;    // LSM6DSO32 ODR used for calibration captures
static const float    STILL_GYRO_DPS   = 1.0f;   // max per-axis gyro std dev while "still"
static const float    STILL_LSM_G      = 0.02f;  // max per-axis LSM accel std dev while "still"
static const float    STILL_ADXL_G     = 0.25f;  // ADXL375 is ~49 mg/LSB, so a much looser gate
static const float    FACE_MIN_G       = 0.8f;   // dominant axis must read at least this to count as a face
// The ADXL375's zero-g offset can be several hundred mg before calibration, so a face can read
// well under 0.8 g. Faces are still ~2 g apart on the dominant axis, so a looser gate is safe.
static const float    FACE_MIN_G_ADXL  = 0.5f;
static const float    ACCEL6_CAPTURE_S = 6.0f;   // capture per orientation (after a 1 s settle window)
static const float    LSM_PASS_G       = 0.01f;  // 6-pos validation: within 1% of +-1 g
static const float    ADXL_PASS_G      = 0.05f;  // ADXL375 validation tolerance (~1 LSB)
// ADXL375 scale match against the LSM6DSO32 (adxlscale)
static const uint16_t SCALE_ODR_HZ     = 833;    // both sensors near 800 Hz so their filters roughly match
static const int      SCALE_BLOCK      = 8;      // average 8 samples (~100 Hz) to cut ADXL quantisation noise
static const float    SCALE_MIN_G      = 2.0f;   // ignore blocks below this: 1 g is only ~20 ADXL counts
static const float    SCALE_MAX_G      = 28.0f;  // stay clear of the LSM6DSO32's 32 g clip
static const float    SCALE_MAX_DPS    = 90.0f;  // rotation makes the two chips feel different accelerations
static const int      SCALE_MIN_BLOCKS = 40;     // usable blocks needed per axis
static const float    SCALE_PASS_RMS   = 0.03f;  // max RMS relative |a| mismatch after the fit

Lsm6dso32 lsm;
Adxl375 adxl;
Bmp280 bmp;
CalData cal;

static const char *FACE_NAME[6] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};

// Last 6-position capture, kept for "dump"
struct FaceSet {
    bool done[6];
    float mean[6][3];
    int count() const { int n = 0; for (bool d : done) n += d; return n; }
};
static FaceSet lsmFaces, adxlFaces;

// ---------------------------------------------------------------------------
// Helpers

// Running mean / variance (Welford) for a 3-axis signal
struct Stats3 {
    uint32_t n = 0;
    double mean[3] = {0, 0, 0}, m2[3] = {0, 0, 0};
    void reset() { *this = Stats3(); }
    void add(const float v[3]) {
        n++;
        for (int i = 0; i < 3; i++) {
            double d = v[i] - mean[i];
            mean[i] += d / n;
            m2[i] += d * (v[i] - mean[i]);
        }
    }
    float sd(int i) const { return n > 1 ? sqrt(m2[i] / (n - 1)) : 0; }
    float maxSd() const { return max(sd(0), max(sd(1), sd(2))); }
    void meanf(float out[3]) const { for (int i = 0; i < 3; i++) out[i] = mean[i]; }
};

static void screen(const char *l0, const char *l1 = "", const char *l2 = "", const char *l3 = "", const char *l4 = "") {
    const char *rows[5] = {l0, l1, l2, l3, l4};
    tft.setTextColor(TFT_TEAL, TFT_BG);
    for (int r = 0; r < 5; r++) {
        char padded[TFT_COLS + 1];
        snprintf(padded, sizeof(padded), "%-*.*s", TFT_COLS, TFT_COLS, rows[r]);
        tft.setCursor(0, r * 16);
        tft.print(padded);
    }
}

// Any input on the serial monitor (e.g. Enter) aborts a running procedure
static bool abortRequested() {
    if (!Serial.available()) return false;
    while (Serial.available()) Serial.read();
    Serial.println("\n** aborted **");
    return true;
}

static void waitForSample() {
    if (lsm.present()) {
        uint32_t t0 = millis();
        while (!lsm.dataReady() && millis() - t0 < 50) delayMicroseconds(200);
    } else {
        delay(1000 / SAMPLE_HZ);
    }
}

static float mag3(const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// Which face points up: index into FACE_NAME, or -1 if no axis is clearly vertical
static int dominantFace(const float a[3], float minG = FACE_MIN_G) {
    int ax = 0;
    for (int i = 1; i < 3; i++) if (fabsf(a[i]) > fabsf(a[ax])) ax = i;
    if (fabsf(a[ax]) < minG) return -1;
    return ax * 2 + (a[ax] < 0 ? 1 : 0);
}

static void faceTruth(int face, float t[3]) {
    t[0] = t[1] = t[2] = 0;
    t[face / 2] = (face % 2 == 0) ? 1.0f : -1.0f;
}

// Solve the n x n (n <= 4) system A x = y in place (Gaussian elimination, partial pivoting)
static bool solveN(double A[4][4], double y[4], double x[4], int n = 4) {
    for (int c = 0; c < n; c++) {
        int p = c;
        for (int r = c + 1; r < n; r++) if (fabs(A[r][c]) > fabs(A[p][c])) p = r;
        if (fabs(A[p][c]) < 1e-12) return false;
        if (p != c) {
            for (int k = 0; k < n; k++) { double t = A[c][k]; A[c][k] = A[p][k]; A[p][k] = t; }
            double t = y[c]; y[c] = y[p]; y[p] = t;
        }
        for (int r = c + 1; r < n; r++) {
            double f = A[r][c] / A[c][c];
            for (int k = c; k < n; k++) A[r][k] -= f * A[c][k];
            y[r] -= f * y[c];
        }
    }
    for (int r = n - 1; r >= 0; r--) {
        double s = y[r];
        for (int k = r + 1; k < n; k++) s -= A[r][k] * x[k];
        x[r] = s / A[r][r];
    }
    return true;
}

// Least-squares fit of accel_cal = M * raw + b from the 6 face means (RocketLoggerV2.md 3.4 step 4).
// Each output axis is fitted independently against the known +-1 g truth vectors.
static bool fitAccel(const FaceSet &fs, AccelCal &out) {
    double AtA[4][4] = {{0}};
    for (int f = 0; f < 6; f++) {
        double row[4] = {fs.mean[f][0], fs.mean[f][1], fs.mean[f][2], 1.0};
        for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) AtA[i][j] += row[i] * row[j];
    }
    for (int axis = 0; axis < 3; axis++) {
        double A[4][4], y[4] = {0}, x[4];
        memcpy(A, AtA, sizeof(A));
        for (int f = 0; f < 6; f++) {
            float t[3];
            faceTruth(f, t);
            double row[4] = {fs.mean[f][0], fs.mean[f][1], fs.mean[f][2], 1.0};
            for (int i = 0; i < 4; i++) y[i] += row[i] * t[axis];
        }
        if (!solveN(A, y, x)) return false;
        for (int j = 0; j < 3; j++) out.M[axis * 3 + j] = x[j];
        out.b[axis] = x[3];
    }
    return true;
}

// Apply a fit to the 6 captures; print per-face errors and return the worst component error.
static float validateAccel(const char *name, const FaceSet &fs, AccelCal &c) {
    float worst = 0, sumSq = 0;
    Serial.printf("  %s check (calibrated reading per face, target +-1 g):\n", name);
    for (int f = 0; f < 6; f++) {
        float cal3[3], t[3];
        calApplyAccel(c, fs.mean[f], cal3);
        faceTruth(f, t);
        float err = 0;
        for (int i = 0; i < 3; i++) err = max(err, fabsf(cal3[i] - t[i]));
        float m = mag3(cal3);
        sumSq += (m - 1) * (m - 1);
        worst = max(worst, err);
        Serial.printf("    %s up: raw [%+.4f %+.4f %+.4f]  cal [%+.4f %+.4f %+.4f]  |a|=%.4f  max err %.4f g\n",
                      FACE_NAME[f], fs.mean[f][0], fs.mean[f][1], fs.mean[f][2], cal3[0], cal3[1], cal3[2], m, err);
    }
    c.rms_err_g = sqrtf(sumSq / 6);
    return worst;
}

static void printAccelCal(const char *name, const AccelCal &a) {
    if (!a.valid) { Serial.printf("  %s accel: not calibrated\n", name); return; }
    Serial.printf("  %s accel (rms |a| error %.4f g):\n", name, a.rms_err_g);
    for (int i = 0; i < 3; i++)
        Serial.printf("    [%+.5f %+.5f %+.5f] * raw + %+.5f\n", a.M[i * 3], a.M[i * 3 + 1], a.M[i * 3 + 2], a.b[i]);
}

static void saveCal() {
    Serial.println(calSave(cal) ? "Saved to NVS." : "!! NVS save FAILED");
}

// ---------------------------------------------------------------------------
// Commands

static void cmdHelp() {
    Serial.println(
        "\nRocket logger calibration tool. Press Enter to abort a running procedure.\n"
        "  scan                 I2C scan and sensor ID check\n"
        "  accel6               guided 6-position accel calibration (LSM6DSO32 + ADXL375)\n"
        "  adxlscale [s]        match ADXL375 scale to the IMU while you shake the board (default 40 s)\n"
        "  adxlscale x|y|z [s]  same, one axis at a time (default 20 s); data adds up across runs\n"
        "  adxlscale reset      drop the collected shake data and start over\n"
        "  gyro [s]             gyro bias capture, board motionless (default 30 s)\n"
        "  baro [s]             barometer ground pressure / noise / drift test (default 60 s)\n"
        "  align [n]            airframe alignment: nose up, then n roll positions in a cradle (default 4)\n"
        "  align show | clear   print / erase the stored airframe alignment\n"
        "  verify [s]           check stored calibration in the current pose (default 3 s)\n"
        "  live                 stream raw + calibrated sensor values at 10 Hz\n"
        "  bus [s] [lsm] [adxl] [bmp]  I2C load test at given rates in Hz (default 5 s, 833 800 100)\n"
        "  fs <g> <dps>         set LSM6DSO32 ranges (4/8/16/32 g, 250/500/1000/2000 dps)\n"
        "  show                 print stored calibration (also as JSON)\n"
        "  dump                 print the last accel6 face averages as CSV (for tools/imu_cal_fit.py)\n"
        "  save | clear         write calibration to NVS / erase it");
}

static void cmdScan() {
    Serial.printf("I2C scan on SDA %d / SCL %d:\n", I2C_SDA, I2C_SCL);
    int found = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (!i2cProbe(a)) continue;
        found++;
        const char *what = "?";
        char idBuf[48];
        if (a == 0x6A || a == 0x6B) {
            uint8_t id = lsmWhoAmI(a);
            snprintf(idBuf, sizeof(idBuf), "LSM6DSxx? WHO_AM_I=0x%02X%s", id,
                     id == 0x6C ? " (LSM6DSO32)" : id == 0x69 ? " (LSM6DS3)" : id == 0x6A ? " (LSM6DS3TR-C/DSL)" : " (unknown)");
            what = idBuf;
        }
        else if (a == 0x53 || a == 0x1D) what = "ADXL375?";
        else if (a == 0x76 || a == 0x77) what = "BMP280?";
        Serial.printf("  0x%02X  %s\n", a, what);
    }
    if (!found) Serial.println("  nothing found - check wiring, power and pull-ups");
    lsm.begin(cal.lsm_acc_fs_g, cal.lsm_gyro_fs_dps, SAMPLE_HZ);
    adxl.begin(SAMPLE_HZ);
    bmp.begin();
    Serial.printf("IMU       %s", lsm.present() ? "OK" : "MISSING");
    if (lsm.present()) {
        Serial.printf(" %s @0x%02X (+-%u g, +-%u dps)", lsm.chipName(), lsm.addr, lsm.accFsG, lsm.gyroFsDps);
        if (!lsm.isDso32())
            Serial.printf("\n          note: this is not an LSM6DSO32. It has no +-32 g range, so it runs at +-%u g", lsm.accFsG);
    }
    Serial.printf("\nADXL375   %s", adxl.present() ? "OK" : "MISSING");
    if (adxl.present()) Serial.printf(" @0x%02X", adxl.addr);
    Serial.printf("\nBMP280    %s", bmp.present() ? "OK" : "MISSING");
    if (bmp.present()) Serial.printf(" @0x%02X%s", bmp.addr, bmp.chipId == 0x60 ? " (BME280)" : "");
    Serial.println();
}

// Sample all IMU channels once
struct ImuSample {
    LsmSample lsm;
    float adxl[3];
};
static void readImu(ImuSample &s) {
    memset(&s, 0, sizeof(s));
    if (lsm.present()) lsm.read(s.lsm);
    if (adxl.present()) adxl.read(s.adxl);
}

// Work out which ADXL375 face was up at each IMU orientation. For each IMU axis, the ADXL375
// reading with that axis up minus the reading with it down cancels the ADXL375's offset and
// leaves ~2 g along whichever ADXL375 axis is parallel to it. That gives the (signed axis)
// mapping between the two chips however they are mounted, as long as their axes are parallel.
static bool mapAdxlFaces(const float adxlAt[6][3], FaceSet &out) {
    memset(&out, 0, sizeof(out));
    bool used[3] = {false, false, false};
    int map[6];
    for (int i = 0; i < 3; i++) {
        float d[3];
        for (int k = 0; k < 3; k++) d[k] = adxlAt[2 * i][k] - adxlAt[2 * i + 1][k];
        int j = 0;
        for (int k = 1; k < 3; k++) if (fabsf(d[k]) > fabsf(d[j])) j = k;
        float off = 0;
        for (int k = 0; k < 3; k++) if (k != j) off = fmaxf(off, fabsf(d[k]));
        Serial.printf("  IMU %s/%s -> ADXL375 difference [%+.2f %+.2f %+.2f] g\n", FACE_NAME[2 * i], FACE_NAME[2 * i + 1], d[0], d[1],
                      d[2]);
        if (fabsf(d[j]) < 1.4f || off > 0.6f || used[j]) {
            Serial.println("  ADXL375 axes don't line up with the IMU's (needs ~2 g on one axis, under 0.6 g on the others).");
            return false;
        }
        used[j] = true;
        int up = 2 * j + (d[j] < 0 ? 1 : 0);   // ADXL face up when IMU +axis i is up
        map[2 * i] = up;
        map[2 * i + 1] = up ^ 1;
    }
    for (int f = 0; f < 6; f++) {
        out.done[map[f]] = true;
        memcpy(out.mean[map[f]], adxlAt[f], sizeof(float) * 3);
    }
    Serial.printf("  ADXL375 faces matched: IMU +X/+Y/+Z up = ADXL %s/%s/%s up\n", FACE_NAME[map[0]], FACE_NAME[map[2]],
                  FACE_NAME[map[4]]);
    return true;
}

static void cmdAccel6() {
    if (!lsm.present() && !adxl.present()) { Serial.println("No accelerometers found (run 'scan')."); return; }
    memset(&lsmFaces, 0, sizeof(lsmFaces));
    memset(&adxlFaces, 0, sizeof(adxlFaces));
    Serial.println(
        "\n6-position accelerometer calibration.\n"
        "Rest the board on a flat, level surface with each face pointing up in turn (+X, -X, +Y, -Y, +Z, -Z).\n"
        "Any order works: it captures automatically once the board is still on a face it hasn't seen.\n"
        "Faces are named by the IMU's axes; the ADXL375 is captured at the same time and matched up at the end.\n"
        "Don't hold it by hand. A jig or a square block gives the best result. Press Enter to abort.");

    // Orientation is decided by the IMU alone (fine resolution, small offset). The ADXL375 is
    // averaged alongside every capture and its faces are worked out afterwards from opposite-face
    // pairs (see mapAdxlFaces), so its large uncalibrated offset can never stall the procedure.
    const bool useLsm = lsm.present();
    const uint32_t settleN = SAMPLE_HZ;                         // 1 s still window before capture
    const uint32_t captureN = (uint32_t)(ACCEL6_CAPTURE_S * SAMPLE_HZ);
    Stats3 g, a, h;                                             // gyro, LSM accel, ADXL accel
    FaceSet orient;                                             // per orientation: the deciding sensor's mean
    float adxlAt[6][3];                                         // ADXL375 mean at each orientation
    memset(&orient, 0, sizeof(orient));
    memset(adxlAt, 0, sizeof(adxlAt));
    bool capturing = false;
    int lastPrompt = -2, target = -1;

    while (orient.count() < 6) {
        if (abortRequested()) return;
        waitForSample();
        ImuSample s;
        readImu(s);
        g.add(s.lsm.gyro);
        a.add(s.lsm.acc);
        h.add(s.adxl);

        if (!capturing) {
            if (g.n < settleN) continue;
            float am[3], hm[3];
            a.meanf(am);
            h.meanf(hm);
            int of = useLsm ? dominantFace(am) : dominantFace(hm, FACE_MIN_G_ADXL);
            bool still = (!useLsm || (g.maxSd() < STILL_GYRO_DPS && a.maxSd() < STILL_LSM_G)) &&
                         (!adxl.present() || h.maxSd() < STILL_ADXL_G);
            if (still && of >= 0 && !orient.done[of]) {
                capturing = true;
                target = of;
                Serial.printf("  %s up: capturing %.0f s, keep still...\n", FACE_NAME[of], ACCEL6_CAPTURE_S);
                char l1[16];
                snprintf(l1, sizeof(l1), "%s UP", FACE_NAME[of]);
                screen("ACCEL 6-POS", l1, "CAPTURING", "KEEP STILL", "");
            } else if (of != lastPrompt) {
                lastPrompt = of;
                char todo[16] = "";
                for (int f = 0; f < 6; f++) if (!orient.done[f]) strncat(todo, FACE_NAME[f], sizeof(todo) - strlen(todo) - 1);
                Serial.printf("  waiting: still on a new face. Done %d/6, remaining: %s\n", orient.count(), todo);
                char l2[20];
                snprintf(l2, sizeof(l2), "DONE %d/6", orient.count());
                screen("ACCEL 6-POS", "TURN TO NEXT", l2, "TODO:", todo);
            }
            g.reset(); a.reset(); h.reset();
            continue;
        }

        if (g.n < captureN) continue;
        capturing = false;
        lastPrompt = -2;
        float am[3], hm[3];
        a.meanf(am);
        h.meanf(hm);
        bool ok = useLsm ? (g.maxSd() < STILL_GYRO_DPS && a.maxSd() < STILL_LSM_G && dominantFace(am) == target)
                         : dominantFace(hm, FACE_MIN_G_ADXL) == target;
        ok = ok && (!adxl.present() || h.maxSd() < STILL_ADXL_G);
        if (!ok) {
            Serial.printf("  rejected: moved during capture (gyro sd %.2f dps, accel sd %.4f g, adxl sd %.3f g). Try again.\n",
                          g.maxSd(), a.maxSd(), h.maxSd());
        } else {
            orient.done[target] = true;
            memcpy(orient.mean[target], useLsm ? am : hm, sizeof(am));
            memcpy(adxlAt[target], hm, sizeof(hm));
            if (useLsm)
                Serial.printf("  IMU     %s: [%+.4f %+.4f %+.4f] g (sd %.4f)\n", FACE_NAME[target], am[0], am[1], am[2], a.maxSd());
            if (adxl.present())
                Serial.printf("  ADXL375 at %s: [%+.3f %+.3f %+.3f] g (sd %.3f)\n", FACE_NAME[target], hm[0], hm[1], hm[2], h.maxSd());
        }
        g.reset(); a.reset(); h.reset();
    }

    bool adxlMapped = adxl.present();
    if (useLsm) {
        lsmFaces = orient;
        if (adxl.present()) adxlMapped = mapAdxlFaces(adxlAt, adxlFaces);
    } else {
        adxlFaces = orient;
    }

    Serial.println("\nAll faces captured. Fitting...");
    bool pass = true;
    if (lsm.present()) {
        AccelCal c;
        calIdentity(c);
        if (!fitAccel(lsmFaces, c)) { Serial.println("  LSM6DSO32 fit failed (degenerate data)"); pass = false; }
        else {
            float worst = validateAccel("LSM6DSO32", lsmFaces, c);
            bool ok = worst < LSM_PASS_G;
            Serial.printf("  LSM6DSO32: worst error %.4f g -> %s\n", worst, ok ? "PASS" : "FAIL");
            c.valid = 1;
            cal.lsm_acc = c;
            cal.lsm_acc_fs_g = lsm.accFsG;
            cal.lsm_gyro_fs_dps = lsm.gyroFsDps;
            pass &= ok;
        }
    }
    if (adxl.present() && !adxlMapped) {
        Serial.printf("  ADXL375: faces could not be matched, not fitted. Its previous calibration (%s) is kept.\n",
                      cal.adxl.valid ? "valid" : "none");
        pass = false;
    } else if (adxl.present()) {
        AccelCal c;
        calIdentity(c);
        if (!fitAccel(adxlFaces, c)) { Serial.println("  ADXL375 fit failed (degenerate data)"); pass = false; }
        else {
            float worst = validateAccel("ADXL375", adxlFaces, c);
            bool ok = worst < ADXL_PASS_G;
            Serial.printf("  ADXL375: worst error %.4f g -> %s\n", worst, ok ? "PASS" : "FAIL");
            c.valid = 1;
            cal.adxl = c;
            if (cal.adxl_scale_valid) Serial.println("  (ADXL375 scale match cleared by the new fit: run 'adxlscale' again)");
            cal.adxl_scale_valid = 0;
            pass &= ok;
        }
    }
    printAccelCal("LSM6DSO32", cal.lsm_acc);
    printAccelCal("ADXL375", cal.adxl);
    if (pass) {
        saveCal();
        screen("ACCEL 6-POS", "PASS", "SAVED", "", "");
    } else {
        Serial.println("Validation failed, so nothing was saved. Re-run 'accel6' on a steadier surface, or 'save' to keep it anyway.");
        screen("ACCEL 6-POS", "FAIL", "NOT SAVED", "SEE SERIAL", "");
    }
}

// ADXL375 scale match (see docs/CALIBRATION.md). The 6-position fit pins the ADXL375 offset well,
// but at 1 g it only sees ~20 counts, so its scale is rough. Here both accelerometers are read
// together while the board is shaken in straight lines, and per-axis ADXL scale factors s are
// fitted so its magnitude matches the (finely calibrated) LSM6DSO32 magnitude:
//     |a_lsm|^2 = sx^2 hx^2 + sy^2 hy^2 + sz^2 hz^2      (h = ADXL after its 6-position fit)
// That is linear in s^2 and needs no knowledge of how the two chips are oriented relative to
// each other. The result is folded into the stored ADXL matrix: M' = diag(s) M, b' = diag(s) b.
// Usable blocks are pooled across runs, so the three axes can be shaken in separate runs
// ("adxlscale x", "adxlscale y", "adxlscale z") and the fit is made once every axis has enough.
// The pool is only valid for the ADXL375 calibration it was collected under, so it is dropped
// whenever that changes (accel6, clear, or a successful scale match).
struct ScalePool {
    double AtA[4][4];
    double Aty[4];
    uint32_t used, kept, axisHits[3];
    float adxlM[9], adxlB[3];   // ADXL calibration the blocks were taken with
    bool active;
};
static ScalePool pool;
static float keepH[6000][3], keepL[6000];   // pooled blocks kept for the residual check

static void poolReset() { memset(&pool, 0, sizeof(pool)); }

static bool poolMatchesCal() {
    return pool.active && !memcmp(pool.adxlM, cal.adxl.M, sizeof(pool.adxlM)) && !memcmp(pool.adxlB, cal.adxl.b, sizeof(pool.adxlB));
}

static void cmdAdxlScale(float secs, int focus) {
    if (!lsm.present() || !adxl.present()) { Serial.println("Needs both the IMU and the ADXL375 (run 'scan')."); return; }
    if (!cal.lsm_acc.valid || !cal.adxl.valid) { Serial.println("Run 'accel6' first: this builds on both 6-position fits."); return; }
    if (secs < 10) secs = 10;
    if (!poolMatchesCal()) {
        poolReset();
        pool.active = true;
        memcpy(pool.adxlM, cal.adxl.M, sizeof(pool.adxlM));
        memcpy(pool.adxlB, cal.adxl.b, sizeof(pool.adxlB));
    }
    if (focus >= 0)
        Serial.printf("\nADXL375 scale match, %c axis: for %.0f s, shake the board firmly back and forth in straight lines\n"
                      "along its %c axis (2-14 g; short, sharp strokes with a hard stop at each end).\n",
                      "XYZ"[focus], secs, "XYZ"[focus]);
    else
        Serial.printf("\nADXL375 scale match: for %.0f s, shake the board firmly back and forth in straight lines,\n"
                      "along each of its axes in turn (2-14 g; short, sharp strokes with a hard stop at each end).\n", secs);
    Serial.printf("Don't twist or swing it in an arc: rotation is rejected. Press Enter to stop early.\n"
                  "Blocks so far (kept between runs): X %lu, Y %lu, Z %lu (need %d each). 'adxlscale reset' starts over.\n",
                  (unsigned long)pool.axisHits[0], (unsigned long)pool.axisHits[1], (unsigned long)pool.axisHits[2],
                  SCALE_MIN_BLOCKS);
    const float maxG = min(SCALE_MAX_G, lsm.accFsG * 0.875f);   // stay below the IMU's clip
    lsm.setOdr(SCALE_ODR_HZ);
    adxl.setOdr(800);

    double (&AtA)[4][4] = pool.AtA;
    double (&Aty)[4] = pool.Aty;
    uint32_t &kept = pool.kept;
    uint32_t (&axisHits)[3] = pool.axisHits;
    uint32_t used = 0, blocks = 0, rotated = 0, outOfRange = 0;
    float peak = 0;
    float sumH[3] = {0, 0, 0}, sumL[3] = {0, 0, 0}, maxRate = 0;
    int inBlock = 0;
    uint32_t start = millis(), lastScreen = 0;

    while (millis() - start < secs * 1000) {
        if (abortRequested()) break;
        waitForSample();
        ImuSample s;
        readImu(s);
        float l[3], h[3];
        calApplyAccel(cal.lsm_acc, s.lsm.acc, l);
        calApplyAccel(cal.adxl, s.adxl, h);
        for (int i = 0; i < 3; i++) { sumL[i] += l[i]; sumH[i] += h[i]; }
        float g[3];
        calApplyGyro(cal, s.lsm.gyro, g);
        maxRate = max(maxRate, mag3(g));
        if (++inBlock < SCALE_BLOCK) continue;

        float L[3], H[3];
        for (int i = 0; i < 3; i++) { L[i] = sumL[i] / SCALE_BLOCK; H[i] = sumH[i] / SCALE_BLOCK; sumL[i] = sumH[i] = 0; }
        float rate = maxRate;
        inBlock = 0;
        maxRate = 0;
        blocks++;
        float lm = mag3(L);
        peak = max(peak, lm);
        if (rate > SCALE_MAX_DPS) { rotated++; continue; }
        if (lm < SCALE_MIN_G || lm > maxG) { outOfRange++; continue; }

        // weighted least squares on s^2, each block normalised so it counts as a relative error
        double w = 1.0 / ((double)lm * lm);
        double row[3] = {H[0] * H[0] * w, H[1] * H[1] * w, H[2] * H[2] * w};
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) AtA[i][j] += row[i] * row[j];
            Aty[i] += row[i] * 1.0;          // target |L|^2 * w = 1
        }
        used++;
        pool.used++;
        float hm2 = H[0] * H[0] + H[1] * H[1] + H[2] * H[2];
        for (int i = 0; i < 3; i++) if (H[i] * H[i] > 0.5f * hm2) axisHits[i]++;
        if (kept < sizeof(keepL) / sizeof(keepL[0])) { memcpy(keepH[kept], H, sizeof(H)); keepL[kept] = lm; kept++; }

        if (millis() - lastScreen > 250) {
            lastScreen = millis();
            char l1[20], l2[20], l3[20];
            snprintf(l1, sizeof(l1), "X%lu Y%lu Z%lu", (unsigned long)axisHits[0], (unsigned long)axisHits[1], (unsigned long)axisHits[2]);
            snprintf(l2, sizeof(l2), "PEAK %.1fg", peak);
            snprintf(l3, sizeof(l3), "%lus LEFT", (unsigned long)(secs - (millis() - start) / 1000));
            char l0[16];
            if (focus >= 0) snprintf(l0, sizeof(l0), "SHAKE ALONG %c", "XYZ"[focus]);
            else snprintf(l0, sizeof(l0), "SHAKE AXES");
            screen("ADXL SCALE", l0, l1, l2, l3);
        }
    }
    lsm.setOdr(SAMPLE_HZ);
    adxl.setOdr(SAMPLE_HZ);

    Serial.printf("  this run: %lu blocks, %lu usable, %lu rotating too fast, %lu outside %.0f-%.0f g. Peak %.1f g\n",
                  (unsigned long)blocks, (unsigned long)used, (unsigned long)rotated, (unsigned long)outOfRange,
                  SCALE_MIN_G, maxG, peak);
    Serial.printf("  pooled usable blocks by ADXL axis: X %lu, Y %lu, Z %lu (need %d each)\n",
                  (unsigned long)axisHits[0], (unsigned long)axisHits[1], (unsigned long)axisHits[2], SCALE_MIN_BLOCKS);
    bool enough = true;
    char missing[8] = "";
    for (int i = 0; i < 3; i++) if (axisHits[i] < (uint32_t)SCALE_MIN_BLOCKS) {
        enough = false;
        size_t n = strlen(missing);
        missing[n] = "xyz"[i];
        missing[n + 1] = 0;
    }
    if (!enough) {
        Serial.printf("  Kept. Still needed on: %s. Run e.g. 'adxlscale %c' to add that axis.\n", missing, missing[0]);
        char l2[20];
        snprintf(l2, sizeof(l2), "NEED: %s", missing);
        screen("ADXL SCALE", "KEPT", l2, "RUN AGAIN", "");
        return;
    }
    double q[4];
    if (!solveN(AtA, Aty, q, 3) || q[0] <= 0 || q[1] <= 0 || q[2] <= 0) {
        Serial.println("  FAIL: the pooled data doesn't give a solution. 'adxlscale reset' and shake again.");
        screen("ADXL SCALE", "FAIL", "SHAKE MORE", "", "");
        return;
    }
    float sc[3] = {(float)sqrt(q[0]), (float)sqrt(q[1]), (float)sqrt(q[2])};
    double before = 0, after = 0;
    for (uint32_t k = 0; k < kept; k++) {
        float hs[3] = {keepH[k][0] * sc[0], keepH[k][1] * sc[1], keepH[k][2] * sc[2]};
        double eb = mag3(keepH[k]) / keepL[k] - 1, ea = mag3(hs) / keepL[k] - 1;
        before += eb * eb;
        after += ea * ea;
    }
    before = sqrt(before / kept);
    after = sqrt(after / kept);
    Serial.printf("  scale factors x%.4f  y%.4f  z%.4f\n", sc[0], sc[1], sc[2]);
    Serial.printf("  RMS |a| mismatch vs LSM6DSO32: %.2f%% before, %.2f%% after\n", 100 * before, 100 * after);
    bool sane = true;
    for (float f : sc) if (f < 0.85f || f > 1.15f) sane = false;
    if (!sane) Serial.println("  a factor is outside 0.85-1.15, which is beyond the ADXL375 datasheet tolerance: check mounting / wiring");
    bool ok = sane && after < SCALE_PASS_RMS;
    if (!ok) {
        Serial.printf("  FAIL (limit %.0f%% RMS): nothing saved. The blocks are kept: harder shakes (5-14 g) on any axis\n"
                      "  add better data, or 'adxlscale reset' to start over.\n", 100 * SCALE_PASS_RMS);
        screen("ADXL SCALE", "FAIL", "NOT SAVED", "SEE SERIAL", "");
        return;
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) cal.adxl.M[i * 3 + j] *= sc[i];
        cal.adxl.b[i] *= sc[i];
        cal.adxl_scale[i] = sc[i];
    }
    cal.adxl_scale_valid = 1;
    cal.adxl_scale_rms = after;
    poolReset();   // the ADXL calibration just changed
    Serial.println("  PASS: folded into the ADXL375 calibration.");
    saveCal();
    char l1[20];
    snprintf(l1, sizeof(l1), "ERR %.1f%%", 100 * after);
    screen("ADXL SCALE", "PASS", l1, "SAVED", "");
}

static void cmdGyro(float secs) {
    if (!lsm.present()) { Serial.println("LSM6DSO32 not found (run 'scan')."); return; }
    if (secs < 5) secs = 5;
    Serial.printf("\nGyro bias: leave the board completely still for %.0f s...\n", secs);
    screen("GYRO BIAS", "KEEP STILL", "", "", "");
    uint32_t n = (uint32_t)(secs * SAMPLE_HZ);
    Stats3 g, a, first, second;
    double tempSum = 0;
    for (uint32_t i = 0; i < n; i++) {
        if (abortRequested()) return;
        waitForSample();
        LsmSample s;
        lsm.read(s);
        g.add(s.gyro);
        a.add(s.acc);
        (i < n / 2 ? first : second).add(s.gyro);
        tempSum += s.temp_c;
        if (i % SAMPLE_HZ == 0) {
            char l2[16];
            snprintf(l2, sizeof(l2), "%lus LEFT", (unsigned long)((n - i) / SAMPLE_HZ));
            screen("GYRO BIAS", "KEEP STILL", l2, "", "");
        }
    }
    float drift[3];
    for (int i = 0; i < 3; i++) drift[i] = second.mean[i] - first.mean[i];
    Serial.printf("  bias  [%+.4f %+.4f %+.4f] dps\n", g.mean[0], g.mean[1], g.mean[2]);
    Serial.printf("  noise [%.4f %.4f %.4f] dps sd, accel sd %.4f g\n", g.sd(0), g.sd(1), g.sd(2), a.maxSd());
    Serial.printf("  drift first->second half [%+.4f %+.4f %+.4f] dps, temp %.1f C\n", drift[0], drift[1], drift[2], tempSum / n);
    if (a.maxSd() > STILL_LSM_G || g.maxSd() > STILL_GYRO_DPS) {
        Serial.println("  FAIL: board moved during capture, nothing saved.");
        screen("GYRO BIAS", "FAIL", "MOVED", "", "");
        return;
    }
    cal.gyro_valid = 1;
    for (int i = 0; i < 3; i++) {
        cal.gyro_bias_dps[i] = g.mean[i];
        cal.gyro_noise_dps[i] = g.sd(i);
    }
    cal.gyro_temp_c = tempSum / n;
    cal.lsm_acc_fs_g = lsm.accFsG;
    cal.lsm_gyro_fs_dps = lsm.gyroFsDps;
    saveCal();
    screen("GYRO BIAS", "PASS", "SAVED", "", "");
}

static void cmdVerify(float secs) {
    if (secs < 1) secs = 1;
    Serial.printf("\nVerifying stored calibration over %.0f s (keep still, any orientation)...\n", secs);
    Stats3 a, h, g;
    uint32_t n = (uint32_t)(secs * SAMPLE_HZ);
    for (uint32_t i = 0; i < n; i++) {
        if (abortRequested()) return;
        waitForSample();
        ImuSample s;
        readImu(s);
        float c[3];
        calApplyAccel(cal.lsm_acc, s.lsm.acc, c); a.add(c);
        calApplyAccel(cal.adxl, s.adxl, c);       h.add(c);
        calApplyGyro(cal, s.lsm.gyro, c);         g.add(c);
    }
    bool all = true;
    char r1[16] = "", r2[16] = "", r3[16] = "";
    if (lsm.present()) {
        float m[3]; a.meanf(m);
        float e = fabsf(mag3(m) - 1);
        bool ok = cal.lsm_acc.valid && e < LSM_PASS_G;
        all &= ok;
        Serial.printf("  LSM6DSO32 accel [%+.4f %+.4f %+.4f] |a|=%.4f g  %s%s\n", m[0], m[1], m[2], mag3(m),
                      ok ? "PASS" : "FAIL", cal.lsm_acc.valid ? "" : " (not calibrated)");
        snprintf(r1, sizeof(r1), "IMU %s", ok ? "OK" : "FAIL");
        float gm = max(fabs(g.mean[0]), max(fabs(g.mean[1]), fabs(g.mean[2])));
        bool gok = cal.gyro_valid && gm < 0.3f;
        all &= gok;
        Serial.printf("  gyro [%+.3f %+.3f %+.3f] dps  %s%s\n", g.mean[0], g.mean[1], g.mean[2],
                      gok ? "PASS" : "FAIL", cal.gyro_valid ? "" : " (no bias stored)");
        snprintf(r3, sizeof(r3), "GYRO %s", gok ? "OK" : "FAIL");
        if (lsm.accFsG != cal.lsm_acc_fs_g || lsm.gyroFsDps != cal.lsm_gyro_fs_dps)
            Serial.println("  note: current LSM6DSO32 ranges differ from the ones this calibration was taken at");
    }
    if (adxl.present()) {
        float m[3]; h.meanf(m);
        float e = fabsf(mag3(m) - 1);
        bool ok = cal.adxl.valid && e < ADXL_PASS_G;
        all &= ok;
        Serial.printf("  ADXL375   accel [%+.3f %+.3f %+.3f] |a|=%.3f g  %s%s\n", m[0], m[1], m[2], mag3(m),
                      ok ? "PASS" : "FAIL", cal.adxl.valid ? "" : " (not calibrated)");
        snprintf(r2, sizeof(r2), "HIGH-G %s", ok ? "OK" : "FAIL");
    }
    Serial.println(all ? "Verify PASS" : "Verify FAIL");
    screen("VERIFY", r1, r2, r3, all ? "PASS" : "FAIL");
}

static void cmdLive() {
    Serial.println("t_ms,ax,ay,az,gx,gy,gz,cax,cay,caz,cgx,cgy,cgz,hx,hy,hz,chx,chy,chz,p_pa,temp_c  (Enter stops)");
    uint32_t last = 0;
    while (!abortRequested()) {
        if (millis() - last < 100) { delay(2); continue; }
        last = millis();
        ImuSample s;
        readImu(s);
        float ca[3], cg[3], ch[3], p = 0, t = 0;
        calApplyAccel(cal.lsm_acc, s.lsm.acc, ca);
        calApplyGyro(cal, s.lsm.gyro, cg);
        calApplyAccel(cal.adxl, s.adxl, ch);
        if (bmp.present()) bmp.read(p, t);
        Serial.printf("%lu,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.2f\n",
                      (unsigned long)last, s.lsm.acc[0], s.lsm.acc[1], s.lsm.acc[2], s.lsm.gyro[0], s.lsm.gyro[1], s.lsm.gyro[2],
                      ca[0], ca[1], ca[2], cg[0], cg[1], cg[2], s.adxl[0], s.adxl[1], s.adxl[2], ch[0], ch[1], ch[2], p, t);
    }
}

// Barometer bench test (RocketLoggerV2.md 3.4 "Barometer calibration", checklist 8.2)
static void cmdBaro(float secs) {
    if (!bmp.present()) { Serial.println("BMP280 not found (run 'scan')."); return; }
    if (secs < 5) secs = 5;
    Serial.printf("\nBarometer test: keep the board still and out of drafts for %.0f s...\n", secs);
    const uint32_t periodMs = 40;                 // ~25 Hz; x16 oversampling gives ~22 Hz new data
    uint32_t n = (uint32_t)(secs * 1000 / periodMs);
    // linear regression of pressure against time for drift, plus mean/variance
    double sumT = 0, sumP = 0, sumTT = 0, sumTP = 0, sumPP = 0, tMin = 1e9, tMax = -1e9, sumTemp = 0;
    float prev = 0, maxStep = 0;
    static float buf[1500];                       // keep samples (up to 60 s) for the 3-sigma spike count
    uint32_t got = 0, start = millis();
    for (uint32_t i = 0; i < n; i++) {
        if (abortRequested()) return;
        while (millis() - start < i * periodMs) delay(1);
        float p, t;
        if (!bmp.read(p, t)) continue;
        double ts = (millis() - start) / 1000.0;
        sumT += ts; sumP += p; sumTT += ts * ts; sumTP += ts * p; sumPP += (double)p * p;
        sumTemp += t; tMin = min(tMin, (double)t); tMax = max(tMax, (double)t);
        if (got) maxStep = max(maxStep, fabsf(p - prev));
        prev = p;
        if (got < sizeof(buf) / sizeof(buf[0])) buf[got] = p;
        got++;
        if (i % 25 == 0) {
            char l1[16], l2[16];
            snprintf(l1, sizeof(l1), "%.1fhPa", p / 100);
            snprintf(l2, sizeof(l2), "%lus LEFT", (unsigned long)((n - i) * periodMs / 1000));
            screen("BARO TEST", l1, l2, "", "");
        }
    }
    if (got < 10) { Serial.println("  too few readings"); return; }
    double mean = sumP / got;
    double sd = sqrt(max(0.0, (sumPP - got * mean * mean) / (got - 1)));
    double slope = (got * sumTP - sumT * sumP) / (got * sumTT - sumT * sumT);   // Pa/s
    uint32_t kept = min(got, (uint32_t)(sizeof(buf) / sizeof(buf[0]))), spikes = 0;
    for (uint32_t i = 0; i < kept; i++) if (fabs(buf[i] - mean) > 3 * sd) spikes++;
    float altSd = pressureToAltitude(mean - sd, mean);
    float altDrift = pressureToAltitude(mean - slope * secs, mean);
    float altStep = pressureToAltitude(mean - maxStep, mean);
    Serial.printf("  p0 (ground pressure) %.2f Pa = %.3f hPa over %lu readings\n", mean, mean / 100, (unsigned long)got);
    Serial.printf("  noise sd %.2f Pa = %.3f m altitude\n", sd, altSd);
    Serial.printf("  drift %+.3f Pa/min = %+.3f m over the test\n", slope * 60, altDrift);
    Serial.printf("  largest step between readings %.2f Pa = %.3f m, >3 sigma readings %lu\n", maxStep, altStep, (unsigned long)spikes);
    Serial.printf("  temperature %.2f C (min %.2f, max %.2f)\n", sumTemp / got, tMin, tMax);
    bool flat = fabsf(altDrift) < 1.0f && altSd < 0.5f && altStep < 1.0f;
    Serial.printf("  %s (limits: drift < 1 m, noise < 0.5 m, step < 1 m)\n", flat ? "PASS: flat and stable" : "CHECK: unstable readings");
    Serial.println("  p0 is measured again by the flight firmware on the pad, so it isn't stored here.");
    char l1[16], l2[16];
    snprintf(l1, sizeof(l1), "SD %.2fm", altSd);
    snprintf(l2, sizeof(l2), "DRIFT %+.1fm", altDrift);
    screen("BARO TEST", l1, l2, flat ? "PASS" : "CHECK", "");
}

// I2C bus budget check (RocketLoggerV2.md 3.3): read each sensor on its own schedule and
// measure what actually happens: read durations, achieved intervals, late reads, errors.
static void cmdBus(float secs, uint16_t lsmHz, uint16_t adxlHz, uint16_t bmpHz) {
    if (secs < 1) secs = 1;
    struct Chan {
        const char *name; bool on; uint16_t hz; uint8_t bytes;
        uint32_t period, next, last, reads, errs, late, durSum, durMax, gapMax;   // zeroed by aggregate init
    } ch[3] = {
        {"LSM6DSO32", lsm.present() && lsmHz > 0, lsmHz, 14},
        {"ADXL375", adxl.present() && adxlHz > 0, adxlHz, 6},
        {"BMP280", bmp.present() && bmpHz > 0, bmpHz, 6},
    };
    if (ch[0].on) lsm.setOdr(lsmHz);
    if (ch[1].on) adxl.setOdr(adxlHz);
    Serial.printf("\nI2C load test for %.0f s at %u kHz...\n", secs, I2C_HZ / 1000);
    screen("I2C BUS TEST", "RUNNING", "", "", "");
    i2cResetStats();
    uint32_t start = micros(), busy = 0;
    for (auto &c : ch) { c.period = c.hz ? 1000000UL / c.hz : 0; c.next = start; c.last = 0; }
    while (micros() - start < secs * 1e6f) {
        uint32_t now = micros();
        for (int k = 0; k < 3; k++) {
            Chan &c = ch[k];
            if (!c.on || (int32_t)(now - c.next) < 0) continue;
            uint32_t t0 = micros();
            bool ok;
            if (k == 0) { LsmSample s; ok = lsm.read(s); }
            else if (k == 1) { float a[3]; ok = adxl.read(a); }
            else { float p, t; ok = bmp.read(p, t); }
            uint32_t t1 = micros(), dur = t1 - t0;
            busy += dur;
            c.reads++;
            if (!ok) c.errs++;
            c.durSum += dur;
            c.durMax = max(c.durMax, dur);
            if (c.last) {
                uint32_t gap = t0 - c.last;
                c.gapMax = max(c.gapMax, gap);
                if (gap > c.period * 3 / 2) c.late++;
            }
            c.last = t0;
            c.next += c.period;
            if ((int32_t)(t1 - c.next) > (int32_t)c.period) c.next = t1;   // fell behind; don't burst to catch up
        }
    }
    float elapsed = (micros() - start) / 1e6f;
    float theoryBits = 0;
    Serial.println("  sensor      target  achieved  read avg/max us  max gap us  late  errors");
    for (auto &c : ch) {
        if (!c.on) { Serial.printf("  %-10s  off / not present\n", c.name); continue; }
        theoryBits += (29 + 9 * c.bytes) * (float)c.hz;      // START, addr+W, reg, rSTART, addr+R, data, STOP
        Serial.printf("  %-10s  %5u  %8.0f  %6lu / %-6lu  %10lu  %4lu  %6lu\n", c.name, c.hz, c.reads / elapsed,
                      (unsigned long)(c.reads ? c.durSum / c.reads : 0), (unsigned long)c.durMax,
                      (unsigned long)c.gapMax, (unsigned long)c.late, (unsigned long)c.errs);
    }
    float theoryPct = 100 * theoryBits / I2C_HZ, busyPct = 100 * busy / 1e6f / elapsed;
    Serial.printf("  theoretical bus load %.1f kbit/s = %.1f%% of %u kHz\n", theoryBits / 1000, theoryPct, I2C_HZ / 1000);
    Serial.printf("  measured time spent in I2C reads %.1f%% (includes driver overhead)\n", busyPct);
    Serial.printf("  driver errors %lu of %lu transactions (last code %u)\n", (unsigned long)i2cStats.errors,
                  (unsigned long)i2cStats.transactions, i2cStats.lastError);
    bool ok = busyPct < 70 && i2cStats.errors == 0;
    for (auto &c : ch) if (c.on && c.late > c.reads / 100) ok = false;
    Serial.println(ok ? "  PASS: under the 60-70% guideline with no errors" : "  CHECK: bus is saturated, late, or erroring at these rates");
    char l1[16], l2[16];
    snprintf(l1, sizeof(l1), "LOAD %.0f%%", busyPct);
    snprintf(l2, sizeof(l2), "ERR %lu", (unsigned long)i2cStats.errors);
    screen("I2C BUS TEST", l1, l2, ok ? "PASS" : "CHECK", "");
    if (lsm.present()) lsm.setOdr(SAMPLE_HZ);
    if (adxl.present()) adxl.setOdr(SAMPLE_HZ);
}


// ---------------------------------------------------------------------------
// Airframe alignment (docs/CALIBRATION.md "Airframe alignment").
// Step 1: rocket standing nose up, roughly vertical: only used to tell nose from tail.
// Step 2: rocket lying in a cradle (V-block or the printed alignment tool) and rolled about its
// own long axis to N positions. Every gravity reading then lies on a cone around the nose axis
// (a flat circle if the cradle is level), so the nose axis is the normal of the plane through the
// readings: the eigenvector of their covariance with the smallest eigenvalue. A cradle that slopes
// along the rocket only shifts the plane, so it doesn't bias the axis (it is reported as slope).
// Position 1 is also stored as the reference mark: the direction that faced straight up.
static AlignCal alignCal;
static bool alignHave = false;

// Symmetric 3x3 eigen decomposition (cyclic Jacobi). Eigenvectors are the columns of V.
static void eigSym3(double A[3][3], double w[3], double V[3][3]) {
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) V[i][j] = i == j;
    for (int sweep = 0; sweep < 50; sweep++) {
        double off = fabs(A[0][1]) + fabs(A[0][2]) + fabs(A[1][2]);
        if (off < 1e-15) break;
        for (int p = 0; p < 2; p++)
            for (int q = p + 1; q < 3; q++) {
                if (fabs(A[p][q]) < 1e-18) continue;
                double th = (A[q][q] - A[p][p]) / (2 * A[p][q]);
                double t = (th >= 0 ? 1 : -1) / (fabs(th) + sqrt(th * th + 1));
                double c = 1 / sqrt(t * t + 1), sn = t * c;
                for (int k = 0; k < 3; k++) {          // A = A J
                    double akp = A[k][p], akq = A[k][q];
                    A[k][p] = c * akp - sn * akq;
                    A[k][q] = sn * akp + c * akq;
                }
                for (int k = 0; k < 3; k++) {          // A = J^T A
                    double apk = A[p][k], aqk = A[q][k];
                    A[p][k] = c * apk - sn * aqk;
                    A[q][k] = sn * apk + c * aqk;
                }
                for (int k = 0; k < 3; k++) {          // V = V J
                    double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - sn * vkq;
                    V[k][q] = sn * vkp + c * vkq;
                }
            }
    }
    for (int i = 0; i < 3; i++) w[i] = A[i][i];
}

static float angleDeg(const float a[3], const float b[3]) {
    float d = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (mag3(a) * mag3(b));
    return acosf(fmaxf(-1.0f, fminf(1.0f, d))) * 57.29578f;
}

static void printAlign(const AlignCal &a) {
    if (!a.valid) { Serial.println("  airframe alignment: not done (logger uses nose = -Y)"); return; }
    const float def[3] = {0, -1, 0};
    Serial.printf("  airframe alignment: nose [%+.4f %+.4f %+.4f] (%.2f deg from -Y), mark [%+.3f %+.3f %+.3f],\n"
                  "    %u positions, fit rms %.2f deg, cradle slope %+.2f deg\n",
                  a.nose[0], a.nose[1], a.nose[2], angleDeg(a.nose, def), a.mark[0], a.mark[1], a.mark[2], a.positions,
                  a.rms_deg, a.slope_deg);
}

static const float ALIGN_CAPTURE_S = 3.0f;   // per position, after a 1 s still window
static const float ALIGN_PASS_RMS  = 0.5f;   // deg, readings off the fitted plane
static const int   ALIGN_MAX_POS   = 12;

// Wait until the IMU is still for 1 s, then average ALIGN_CAPTURE_S of calibrated accel.
// accept(): decides whether the still pose is a new one. Returns false on abort.
template <typename F>
static bool alignCapture(float out[3], F accept) {
    const uint32_t settleN = SAMPLE_HZ, captureN = (uint32_t)(ALIGN_CAPTURE_S * SAMPLE_HZ);
    Stats3 g, a;
    bool capturing = false;
    for (;;) {
        if (abortRequested()) return false;
        waitForSample();
        LsmSample s;
        lsm.read(s);
        float c[3], gc[3];
        calApplyAccel(cal.lsm_acc, s.acc, c);
        calApplyGyro(cal, s.gyro, gc);
        g.add(gc);
        a.add(c);
        bool still = g.maxSd() < STILL_GYRO_DPS && a.maxSd() < STILL_LSM_G;
        if (!capturing) {
            if (g.n < settleN) continue;
            float m[3];
            a.meanf(m);
            if (still && fabsf(mag3(m) - 1) < 0.1f && accept(m)) {
                capturing = true;
                Serial.printf("  capturing %.0f s, keep still...\n", ALIGN_CAPTURE_S);
            }
            g.reset(); a.reset();
            continue;
        }
        if (g.n < captureN) continue;
        if (!still) {
            Serial.printf("  rejected: moved (gyro sd %.2f dps, accel sd %.4f g). Hold it still and try again.\n", g.maxSd(),
                          a.maxSd());
            capturing = false;
            g.reset(); a.reset();
            continue;
        }
        a.meanf(out);
        return true;
    }
}

static void cmdAlign(int positions) {
    if (!lsm.present()) { Serial.println("LSM6DSO32 not found (run 'scan')."); return; }
    if (positions < 3) positions = 3;
    if (positions > ALIGN_MAX_POS) positions = ALIGN_MAX_POS;
    if (!cal.lsm_acc.valid) Serial.println("Note: no accel calibration stored, run accel6 first for the best result.");
    Serial.printf(
        "\nAirframe alignment, %d roll positions. Assemble the rocket with the logger in its bay (motor optional).\n"
        "Step 1: stand the rocket NOSE UP, roughly vertical (leaning in a corner is fine), and let go.\n"
        "Press Enter to abort.\n", positions);
    screen("ALIGN", "STEP 1", "NOSE UP", "LET GO", "");
    float up[3];
    if (!alignCapture(up, [](const float m[3]) { return true; })) return;
    Serial.printf("  nose up: [%+.4f %+.4f %+.4f] g\n", up[0], up[1], up[2]);

    Serial.printf(
        "Step 2: lay the rocket in the cradle (V-block / printed alignment tool) with the reference mark (e.g. the\n"
        "rail buttons) facing straight UP, and let go. Then roll it about its long axis to %d positions roughly\n"
        "%d deg apart, letting go each time. Each one captures by itself once it is still.\n",
        positions, 360 / positions);
    float pos[ALIGN_MAX_POS][3];
    int n = 0;
    const float minSep = fminf(60.0f, 0.6f * 360.0f / positions);
    while (n < positions) {
        char l2[16];
        snprintf(l2, sizeof(l2), "POS %d/%d", n + 1, positions);
        screen("ALIGN", "STEP 2 ROLL", l2, n ? "ROLL + LET GO" : "MARK UP", "");
        Serial.printf("  waiting for position %d/%d...\n", n + 1, positions);
        bool ok = alignCapture(pos[n], [&](const float m[3]) {
            float t = angleDeg(m, up);
            if (t < 60 || t > 120) return false;        // not lying down yet (or still standing up)
            for (int i = 0; i < n; i++) if (angleDeg(m, pos[i]) < minSep) return false;
            return true;
        });
        if (!ok) return;
        Serial.printf("  position %d: [%+.4f %+.4f %+.4f] g\n", n + 1, pos[n][0], pos[n][1], pos[n][2]);
        n++;
    }

    double c[3] = {0, 0, 0}, C[3][3] = {{0}};
    for (int i = 0; i < n; i++) for (int k = 0; k < 3; k++) c[k] += pos[i][k] / n;
    for (int i = 0; i < n; i++)
        for (int r = 0; r < 3; r++)
            for (int k = 0; k < 3; k++) C[r][k] += (pos[i][r] - c[r]) * (pos[i][k] - c[k]) / n;
    double w[3], V[3][3];
    eigSym3(C, w, V);
    int lo = 0, mid = 0;
    for (int i = 1; i < 3; i++) if (w[i] < w[lo]) lo = i;
    for (int i = 0; i < 3; i++) if (i != lo && (mid == lo || w[i] < w[mid])) mid = i;
    float nose[3] = {(float)V[0][lo], (float)V[1][lo], (float)V[2][lo]};
    float m = mag3(nose);
    for (int k = 0; k < 3; k++) nose[k] /= m;
    if (nose[0] * up[0] + nose[1] * up[1] + nose[2] * up[2] < 0) for (int k = 0; k < 3; k++) nose[k] = -nose[k];

    double cn = c[0] * nose[0] + c[1] * nose[1] + c[2] * nose[2], ss = 0;
    for (int i = 0; i < n; i++) {
        double d = pos[i][0] * nose[0] + pos[i][1] * nose[1] + pos[i][2] * nose[2] - cn;
        double e = asin(fmax(-1.0, fmin(1.0, d / mag3(pos[i])))) * 57.29578;
        ss += e * e;
    }
    AlignCal a;
    alignDefaults(a);
    a.positions = n;
    memcpy(a.nose, nose, sizeof(nose));
    a.rms_deg = sqrt(ss / n);
    a.slope_deg = asin(fmax(-1.0, fmin(1.0, cn))) * 57.29578;
    float p1n = pos[0][0] * nose[0] + pos[0][1] * nose[1] + pos[0][2] * nose[2];
    float mk[3] = {pos[0][0] - p1n * nose[0], pos[0][1] - p1n * nose[1], pos[0][2] - p1n * nose[2]};
    float mm = mag3(mk);
    for (int k = 0; k < 3; k++) a.mark[k] = mk[k] / mm;
    a.valid = 1;

    float upErr = angleDeg(nose, up);
    bool spread = w[mid] > 0.1;                 // readings must go round, not just rock back and forth
    bool pass = spread && a.rms_deg < ALIGN_PASS_RMS && fabsf(a.slope_deg) < 10 && upErr < 30;
    printAlign(a);
    Serial.printf("  nose-up check: rocket stood %.1f deg off vertical in step 1\n", upErr);
    if (!spread) Serial.println("  FAIL: positions don't go round the rocket, roll it further between captures.");
    if (a.rms_deg >= ALIGN_PASS_RMS)
        Serial.println("  FAIL: readings don't sit on one plane: the rocket shifted along the cradle or the cradle rocks.");
    if (fabsf(a.slope_deg) >= 10) Serial.println("  FAIL: cradle slopes more than 10 deg along the rocket.");
    if (upErr >= 30) Serial.println("  FAIL: step 1 doesn't agree with the fit (was the rocket nose up?).");
    if (pass) {
        alignCal = a;
        alignHave = true;
        Serial.println(alignSave(a) ? "Saved to NVS (key 'align'). The logger uses it from its next boot." : "!! NVS save FAILED");
        screen("ALIGN", "PASS", "SAVED", "", "");
    } else {
        Serial.println("Nothing saved. Previous alignment kept.");
        screen("ALIGN", "FAIL", "NOT SAVED", "SEE SERIAL", "");
    }
}

static void cmdShow() {
    Serial.printf("\nCalibration (LSM6DSO32 at +-%u g, +-%u dps):\n", cal.lsm_acc_fs_g, cal.lsm_gyro_fs_dps);
    printAccelCal("LSM6DSO32", cal.lsm_acc);
    printAccelCal("ADXL375", cal.adxl);
    if (cal.gyro_valid)
        Serial.printf("  gyro bias [%+.4f %+.4f %+.4f] dps, noise [%.4f %.4f %.4f], at %.1f C\n", cal.gyro_bias_dps[0],
                      cal.gyro_bias_dps[1], cal.gyro_bias_dps[2], cal.gyro_noise_dps[0], cal.gyro_noise_dps[1],
                      cal.gyro_noise_dps[2], cal.gyro_temp_c);
    else
        Serial.println("  gyro bias: not calibrated");
    if (cal.adxl_scale_valid)
        Serial.printf("  ADXL375 scale matched to LSM6DSO32: x%.4f x%.4f x%.4f (rms mismatch %.2f%%)\n", cal.adxl_scale[0],
                      cal.adxl_scale[1], cal.adxl_scale[2], 100 * cal.adxl_scale_rms);
    else
        Serial.println("  ADXL375 scale match: not done (6-position scale only)");
    printAlign(alignCal);

    auto jsonAccel = [](const char *key, const AccelCal &a) {
        Serial.printf("\"%s\":{\"valid\":%d,\"M\":[", key, a.valid);
        for (int i = 0; i < 9; i++) Serial.printf("%s%.6f", i ? "," : "", a.M[i]);
        Serial.printf("],\"b\":[%.6f,%.6f,%.6f],\"rms_err_g\":%.5f}", a.b[0], a.b[1], a.b[2], a.rms_err_g);
    };
    Serial.printf("JSON {\"lsm_acc_fs_g\":%u,\"lsm_gyro_fs_dps\":%u,", cal.lsm_acc_fs_g, cal.lsm_gyro_fs_dps);
    jsonAccel("lsm_acc", cal.lsm_acc);
    Serial.print(",");
    jsonAccel("adxl", cal.adxl);
    Serial.printf(",\"gyro\":{\"valid\":%d,\"bias_dps\":[%.5f,%.5f,%.5f],\"temp_c\":%.2f}", cal.gyro_valid,
                  cal.gyro_bias_dps[0], cal.gyro_bias_dps[1], cal.gyro_bias_dps[2], cal.gyro_temp_c);
    Serial.printf(",\"adxl_scale\":{\"valid\":%d,\"scale\":[%.5f,%.5f,%.5f],\"rms\":%.5f}", cal.adxl_scale_valid,
                  cal.adxl_scale[0], cal.adxl_scale[1], cal.adxl_scale[2], cal.adxl_scale_rms);
    Serial.printf(",\"align\":{\"valid\":%d,\"nose\":[%.5f,%.5f,%.5f],\"mark\":[%.4f,%.4f,%.4f],\"rms_deg\":%.3f,\"slope_deg\":%.3f}}\n",
                  alignCal.valid, alignCal.nose[0], alignCal.nose[1], alignCal.nose[2], alignCal.mark[0], alignCal.mark[1],
                  alignCal.mark[2], alignCal.rms_deg, alignCal.slope_deg);
}

static void cmdDump() {
    Serial.println("sensor,face,ax,ay,az");
    for (int f = 0; f < 6; f++)
        if (lsmFaces.done[f]) Serial.printf("lsm6dso32,%s,%.6f,%.6f,%.6f\n", FACE_NAME[f], lsmFaces.mean[f][0], lsmFaces.mean[f][1], lsmFaces.mean[f][2]);
    for (int f = 0; f < 6; f++)
        if (adxlFaces.done[f]) Serial.printf("adxl375,%s,%.6f,%.6f,%.6f\n", FACE_NAME[f], adxlFaces.mean[f][0], adxlFaces.mean[f][1], adxlFaces.mean[f][2]);
}

static void cmdFs(int g, int dps) {
    if (!(g == 4 || g == 8 || g == 16 || g == 32) || !(dps == 250 || dps == 500 || dps == 1000 || dps == 2000)) {
        Serial.println("usage: fs <4|8|16|32> <250|500|1000|2000>  (LSM6DS3-family chips: 4|8|16)");
        return;
    }
    lsm.begin(g, dps, SAMPLE_HZ);
    g = lsm.accFsG;
    Serial.printf("IMU now at +-%d g, +-%d dps. Use the same ranges as the flight firmware, then re-run accel6 and gyro.\n", g, dps);
    if (g != cal.lsm_acc_fs_g || dps != cal.lsm_gyro_fs_dps)
        Serial.println("Stored calibration was taken at different ranges.");
}

static void idleScreen() {
    char l1[16], l2[16], l3[16];
    snprintf(l1, sizeof(l1), "IMU%c HG%c BA%c", lsm.present() ? '+' : '-', adxl.present() ? '+' : '-', bmp.present() ? '+' : '-');
    snprintf(l2, sizeof(l2), "ACC %s %s%s", cal.lsm_acc.valid ? "OK" : "--", cal.adxl.valid ? "OK" : "--",
             cal.adxl_scale_valid ? "+S" : "");
    snprintf(l3, sizeof(l3), "GYRO %s AL %s", cal.gyro_valid ? "OK" : "--", alignHave ? "OK" : "--");
    screen("CAL MODE", l1, l2, l3, "SERIAL:help");
}

static void handleLine(char *line) {
    char *cmd = strtok(line, " \t");
    if (!cmd) return;
    char *a1 = strtok(nullptr, " \t"), *a2 = strtok(nullptr, " \t"), *a3 = strtok(nullptr, " \t"), *a4 = strtok(nullptr, " \t");
    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) cmdHelp();
    else if (!strcmp(cmd, "scan")) cmdScan();
    else if (!strcmp(cmd, "accel6")) cmdAccel6();
    else if (!strcmp(cmd, "adxlscale")) {
        int focus = a1 && a1[1] == 0 ? (strchr("xX", a1[0]) ? 0 : strchr("yY", a1[0]) ? 1 : strchr("zZ", a1[0]) ? 2 : -1) : -1;
        if (a1 && !strcmp(a1, "reset")) { poolReset(); Serial.println("ADXL375 scale-match data cleared."); }
        else if (focus >= 0) cmdAdxlScale(a2 ? atof(a2) : 20, focus);
        else cmdAdxlScale(a1 ? atof(a1) : 40, -1);
    }
    else if (!strcmp(cmd, "gyro")) cmdGyro(a1 ? atof(a1) : 30);
    else if (!strcmp(cmd, "baro")) cmdBaro(a1 ? atof(a1) : 60);
    else if (!strcmp(cmd, "verify")) cmdVerify(a1 ? atof(a1) : 3);
    else if (!strcmp(cmd, "live")) cmdLive();
    else if (!strcmp(cmd, "bus")) cmdBus(a1 ? atof(a1) : 5, a2 ? atoi(a2) : 833, a3 ? atoi(a3) : 800, a4 ? atoi(a4) : 100);
    else if (!strcmp(cmd, "fs")) cmdFs(a1 ? atoi(a1) : 0, a2 ? atoi(a2) : 0);
    else if (!strcmp(cmd, "align")) {
        if (a1 && !strcmp(a1, "show")) printAlign(alignCal);
        else if (a1 && !strcmp(a1, "clear")) {
            alignErase();
            alignDefaults(alignCal);
            alignHave = false;
            Serial.println("Airframe alignment erased (logger falls back to nose = -Y).");
        } else cmdAlign(a1 ? atoi(a1) : 4);
    }
    else if (!strcmp(cmd, "show")) cmdShow();
    else if (!strcmp(cmd, "dump")) cmdDump();
    else if (!strcmp(cmd, "save")) saveCal();
    else if (!strcmp(cmd, "clear")) {
        calErase();
        calDefaults(cal);
        lsm.begin(cal.lsm_acc_fs_g, cal.lsm_gyro_fs_dps, SAMPLE_HZ);
        Serial.println("Calibration erased.");
    } else Serial.printf("Unknown command '%s', type 'help'.\n", cmd);
    idleScreen();
}

void setup() {
    Serial.begin(115200);
    delay(1500);                                  // give the USB serial monitor time to attach

    pinMode(VEXT_CTRL, OUTPUT);
    digitalWrite(VEXT_CTRL, HIGH);
    pinMode(TFT_LED_K, OUTPUT);
    digitalWrite(TFT_LED_K, HIGH);
    delay(100);
    tftSPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
    tft.initR(INITR_MINI160x80);
    tft.invertDisplay(true);
    tft.setColRowStart(26, 1);
    tft.setRotation(1);
    tft.fillScreen(TFT_BG);
    tft.setTextSize(2);
    tft.setTextWrap(false);

    bool haveCal = calLoad(cal);
    alignHave = alignLoad(alignCal);
    if (!alignHave) alignDefaults(alignCal);
    i2cBegin();
    Serial.println("\n=== Rocket logger calibration mode ===");
    Serial.println(haveCal ? "Loaded stored calibration." : "No stored calibration yet.");
    cmdScan();
    cmdHelp();
    idleScreen();
    Serial.print("> ");
}

void loop() {
    static char buf[96];
    static size_t len = 0;
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\r' || c == '\n') {
            if (!len) continue;
            buf[len] = 0;
            Serial.println(buf);
            delay(20);                            // swallow the rest of a CR/LF so it doesn't abort the command
            while (Serial.peek() == '\r' || Serial.peek() == '\n') Serial.read();
            handleLine(buf);
            len = 0;
            Serial.print("> ");
        } else if (len < sizeof(buf) - 1) {
            buf[len++] = c;
        }
    }
}
