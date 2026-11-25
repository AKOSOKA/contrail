// Replays a flight from an exported flight-log CSV through FlightEstimator, so estimator
// changes can be checked against real data (flight 1: logs/flightlog_boot118.csv, boot 117).
//
//   g++ -O2 -std=c++17 -I../lib/flight_core replay_log.cpp ../lib/flight_core/flight_estimator.cpp -o replay_log
//   ./replay_log ../logs/flightlog_boot118.csv 117 flight1_cal.txt
//
// The cal file holds the stored calibration the flight used (the `show` printout of the
// calibration firmware, retyped as "lsm_M <9 numbers>", "lsm_b <3>", "gyro_bias <3>",
// optional "nose <3>"). Newer logs carry it in their "cal ..." text records.
//
// Limits: log rows are 10 ms averages (the firmware sees every sample), ADXL375 values in
// older logs are the peak sample per row, and the pad is seeded from the last 60 s of 1 Hz
// pad rows (the pad calibration needs a high-rate still window the log does not keep).
// It runs twice: as the estimator behaved on the day (IMU only, no tumble detection) and
// with the current fusion and fallback.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <random>
#include <string>
#include <vector>
#include "flight_estimator.h"

struct Row { char type; uint32_t t; std::string state; float a[3], g[3], h[3], p; int boot; };

static std::vector<std::string> split(const std::string &s) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : s) { if (c == ',') { out.push_back(cur); cur.clear(); } else cur += c; }
    out.push_back(cur);
    return out;
}

struct Cal { float M[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, b[3] = {0, 0, 0}, gb[3] = {0, 0, 0}, nose[3] = {0, -1, 0}; };

static bool readCal(const char *path, Cal &c) {
    FILE *f = fopen(path, "r");
    if (!f) return false;
    char key[32];
    while (fscanf(f, "%31s", key) == 1) {
        float *dst = nullptr;
        int n = 0;
        if (!strcmp(key, "lsm_M")) { dst = c.M; n = 9; }
        else if (!strcmp(key, "lsm_b")) { dst = c.b; n = 3; }
        else if (!strcmp(key, "gyro_bias")) { dst = c.gb; n = 3; }
        else if (!strcmp(key, "nose")) { dst = c.nose; n = 3; }
        for (int i = 0; i < n; i++) if (fscanf(f, "%f", &dst[i]) != 1) { fclose(f); return false; }
        if (!dst) { int ch; while ((ch = fgetc(f)) != '\n' && ch != EOF) {} }
    }
    fclose(f);
    return true;
}

struct Result { float maxH = 0, maxV = 0, apH = -1, apT = -1, lostT = -1; int lostWhy = 0; };
static Result res;
static uint32_t liftoffMs = 0;
static void onEvent(const FlightEvent &e, void *) {
    if (e.code == EVT_LIFTOFF) liftoffMs = e.t_ms;
    if (e.code == EVT_APOGEE && res.apT < 0) { res.apT = (e.t_ms - liftoffMs) / 1000.0f; res.apH = e.h; }
    if (e.code == EVT_IMU_LOST && res.lostT < 0) { res.lostT = (e.t_ms - liftoffMs) / 1000.0f; res.lostWhy = e.a; }
}

static Result run(const std::vector<Row> &rows, const Cal &cal, bool current) {
    res = Result();
    liftoffMs = 0;
    FlightEstimator est;
    if (!current) { est.lostRatePerpDps = 1e9f; est.lostTiltDeg = 1e9f; }
    FlightConfig cfg;
    est.begin(cfg, onEvent, nullptr);
    est.setNoseAxis(cal.nose);
    std::mt19937 rng(1);
    std::normal_distribution<float> n(0, 1);

    auto feed = [&](uint32_t t, float dt, const Row &r) {
        ImuInput in;
        float raw[3];
        in.accClip = in.gyroClip = false;
        for (int i = 0; i < 3; i++) {
            raw[i] = r.a[i];
            if (fabsf(r.a[i]) >= 15.98f) in.accClip = true;
            if (fabsf(r.g[i]) >= 2290.0f) in.gyroClip = true;
            in.gyro[i] = r.g[i] - cal.gb[i];
            in.highg[i] = r.h[i];
        }
        for (int i = 0; i < 3; i++) in.acc[i] = cal.M[i * 3] * raw[0] + cal.M[i * 3 + 1] * raw[1] + cal.M[i * 3 + 2] * raw[2] + cal.b[i];
        in.highgClip = sqrtf(r.h[0] * r.h[0] + r.h[1] * r.h[1] + r.h[2] * r.h[2]) > 195.0f;
        in.highgValid = current;
        if (!current) in.accClip = in.gyroClip = false;   // the old estimator had no clip flags
        est.updateImu(t, dt, in);
    };

    // find liftoff in the log: first 100 Hz row whose |a| > 2.5 g after the pad
    size_t first = 0;
    while (first < rows.size() && !(rows[first].state == "BOOST")) first++;
    if (first == rows.size()) { printf("no BOOST rows for this boot\n"); exit(1); }
    while (first > 0 && rows[first - 1].t + 20 > rows[first].t) first--;   // back over the pre-trigger rows
    uint32_t t0 = rows[first].t;

    // seed the pad: mean of the 1 Hz rows in the last 60 s before the pre-trigger
    Row pad = {};
    int np = 0;
    float pp = 0;
    for (size_t i = 0; i < first; i++)
        if (rows[i].t + 60000 > t0 && rows[i].t < t0) {
            for (int k = 0; k < 3; k++) { pad.a[k] += rows[i].a[k]; pad.g[k] += rows[i].g[k]; pad.h[k] += rows[i].h[k]; }
            pp += rows[i].p;
            np++;
        }
    if (!np) { printf("no pad rows\n"); exit(1); }
    for (int k = 0; k < 3; k++) { pad.a[k] /= np; pad.g[k] /= np; pad.h[k] /= np; }
    pp /= np;
    uint32_t t = t0 - 30000;
    for (int i = 0; i < 3000; i++, t += 10) {   // 30 s of pad at 100 Hz
        Row r = pad;
        for (int k = 0; k < 3; k++) { r.a[k] += 0.002f * n(rng); r.g[k] += 0.05f * n(rng); r.h[k] += 0.03f * n(rng); }
        feed(t, 0.01f, r);
        if (i % 4 == 0) est.updateBaro(t, pp + 2.0f * n(rng));
    }
    // then the logged flight
    float lastP = -1;
    uint32_t lastT = t0 - 10;
    for (size_t i = first; i < rows.size(); i++) {
        const Row &r = rows[i];
        if (r.t <= lastT) continue;
        if (r.t - lastT > 200) break;   // back to the 1 Hz landed rate
        feed(r.t, (r.t - lastT) / 1000.0f, r);
        if (r.p != lastP && r.p > 0) { est.updateBaro(r.t, r.p); lastP = r.p; }
        lastT = r.t;
        const EstimatorSnapshot &s = est.snap();
        if (s.liftoff_ms) { if (s.h > res.maxH) res.maxH = s.h; if (s.v > res.maxV) res.maxV = s.v; }
        if (getenv("TRACE") && current && s.liftoff_ms && (r.t - s.liftoff_ms) % 250 < 10 && r.t - s.liftoff_ms < 8000)
            printf("  T+%.2f %-7s h %6.1f v %6.1f baro %6.1f acc_vert %7.1f\n", (r.t - s.liftoff_ms) / 1000.0, flightStateName(s.state), s.h, s.v, s.baro_h, s.acc_vert);
    }
    return res;
}

int main(int argc, char **argv) {
    if (argc < 4) { fprintf(stderr, "usage: %s flightlog.csv boot cal.txt\n", argv[0]); return 2; }
    Cal cal;
    if (!readCal(argv[3], cal)) { fprintf(stderr, "cannot read %s\n", argv[3]); return 2; }
    int wantBoot = atoi(argv[2]);
    FILE *f = fopen(argv[1], "r");
    if (!f) { fprintf(stderr, "cannot open %s\n", argv[1]); return 2; }
    std::vector<Row> rows;
    char line[1024];
    int boot = -1;
    fgets(line, sizeof(line), f);   // header
    while (fgets(line, sizeof(line), f)) {
        std::string s(line);
        if (!s.empty() && s.back() == '\n') s.pop_back();
        auto c = split(s);
        if (c.size() < 13) continue;
        if (c[0] == "B") { const char *p = strstr(line, "boot="); boot = p ? atoi(p + 5) : -1; continue; }
        if (c[0] != "S" || boot != wantBoot) continue;
        Row r;
        r.type = 'S';
        r.t = (uint32_t)strtoul(c[1].c_str(), nullptr, 10);
        r.state = c[2];
        for (int k = 0; k < 3; k++) { r.a[k] = atof(c[3 + k].c_str()); r.g[k] = atof(c[6 + k].c_str()); r.h[k] = atof(c[9 + k].c_str()); }
        r.p = atof(c[12].c_str());
        r.boot = boot;
        rows.push_back(r);
    }
    fclose(f);
    printf("%zu sensor rows for boot %d\n", rows.size(), wantBoot);
    const char *names[2] = {"As flown (IMU only, no tumble detection)", "Current (ADXL375 fusion, clip flags, baro fallback)"};
    for (int k = 0; k < 2; k++) {
        Result r = run(rows, cal, k == 1);
        printf("%-52s max height %6.1f m  max velocity %6.1f m/s  apogee event %6.1f m at T+%.2f s",
               names[k], r.maxH, r.maxV, r.apH, r.apT);
        if (r.lostT >= 0) printf("  attitude lost T+%.2f s (%s)", r.lostT, r.lostWhy == 1 ? "rate" : "tilt");
        printf("\n");
    }
    return 0;
}
