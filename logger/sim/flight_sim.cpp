// PC flight simulation for the logger's estimator / FSM / pyro logic.
// Generates a synthetic flight (pad wait, boost, coast, apogee, drogue, main,
// landing) with sensor noise, spikes, barometer lag and a transonic-style baro
// glitch, feeds it through FlightEstimator exactly like the firmware does and
// checks the detected events against the truth. It flies three times: a standard
// 15 C day, a 0 C day with the pad temperature given to the estimator, and the same
// cold day without it (to show what the temperature correction buys).
//
//   g++ -O2 -std=c++17 -I../lib/flight_core flight_sim.cpp ../lib/flight_core/flight_estimator.cpp -o flight_sim && ./flight_sim
//
// Pre-flight checklist item 9 in RocketLoggerV2.md.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <random>
#include "flight_estimator.h"

static std::mt19937 rng(42);
static float gauss(float s) { std::normal_distribution<float> d(0, s); return d(rng); }
static float uni() { std::uniform_real_distribution<float> d(0, 1); return d(rng); }

struct Logged { uint32_t t; uint8_t code, a, b; float h, v; };
static Logged events[64];
static int nEvents = 0;

static bool verbose = true;

static void onEvent(const FlightEvent &e, void *) {
    if (nEvents < 64) events[nEvents++] = {e.t_ms, e.code, e.a, e.b, e.h, e.v};
    if (!verbose) return;
    static const char *names[] = {"", "STATE", "LIFTOFF", "APOGEE", "PYRO_DROGUE", "PYRO_MAIN",
                                  "PYRO_DROGUE_BACKUP", "PYRO_MAIN_BACKUP", "TOUCHDOWN", "CALIBRATED", "BARO_FORCED"};
    if (e.code == EVT_STATE_CHANGE)
        printf("  %8.3f s  %-18s %s -> %s  (h=%.1f v=%.1f)\n", e.t_ms / 1000.0, names[e.code], flightStateName(e.b),
               flightStateName(e.a), e.h, e.v);
    else
        printf("  %8.3f s  %-18s h=%.1f v=%.1f a=%u\n", e.t_ms / 1000.0, names[e.code], e.h, e.v, e.a);
}

static const Logged *find(uint8_t code) {
    for (int i = 0; i < nEvents; i++) if (events[i].code == code) return &events[i];
    return nullptr;
}

static int failures = 0;
static void check(bool ok, const char *what) {
    printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failures++;
}

// Pressure at height h in an atmosphere whose ground temperature is tC (6.5 K/km lapse).
// At 15 C this is the standard atmosphere the estimator's formula assumes.
static float heightToPressure(float h, float p0, float tC) {
    return p0 * powf(1.0f - h * 0.0065f / (tC + 273.15f), 5.255f);
}

// Truth model for one flight
struct Truth {
    double h = 0, v = 0, a = 0;
    bool launched = false, drogue = false, main = false, landed = false;
    double tLaunch = 0, tApogee = -1, hApogee = 0, tMainOpen = -1;
};

// Flies one synthetic flight. airTempC: true ground air temperature. estTempC: value
// given to the estimator (NaN = not set, standard 15 C). Returns the apogee error in %.
static float runFlight(const char *title, float airTempC, float estTempC, bool fullChecks) {
    printf("=== %s ===\n", title);
    nEvents = 0;
    verbose = fullChecks;
    const double LAUNCH_T = 25.0;      // pad wait (calibration + ready)
    const double BURN_S = 2.5;
    const double THRUST = 75.0;        // m/s^2 specific thrust
    const double K_DRAG = 0.0012;      // body drag coefficient (1/m)
    const double DROGUE_V = 22.0, MAIN_V = 6.0;
    const float  TILT_DEG = 5.0f;      // rail angle, rocket nose = body +Z
    const float  GYRO_BIAS[3] = {0.6f, -0.4f, 0.25f};

    FlightConfig cfg;
    cfg.drogue_delay_s = 1.0f;
    cfg.main_alt_m = 150.0f;
    cfg.drogue_backup_s = 20.0f;
    cfg.main_backup_s = 90.0f;

    FlightEstimator est;
    est.begin(cfg, onEvent, nullptr);
    if (estTempC == estTempC) est.setPadTempC(estTempC);

    Truth tr;
    const double dt = 0.002;   // 500 Hz IMU like the firmware
    float baroLagged = 101325.0f;
    float ct = cosf(TILT_DEG * 0.0174533f), st = sinf(TILT_DEG * 0.0174533f);
    double tFinal = 400;
    if (verbose) printf("Event log:\n");

    for (int step = 0; step * dt < tFinal; step++) {
        double t = step * dt;
        uint32_t t_ms = (uint32_t)llround(t * 1000);

        // ---- truth dynamics (vertical only) ----
        double a = 0;
        if (t >= LAUNCH_T && !tr.landed) {
            if (!tr.launched) { tr.launched = true; tr.tLaunch = t; }
            double tb = t - tr.tLaunch;
            double drag = -K_DRAG * tr.v * fabs(tr.v);
            a = (tb < BURN_S ? THRUST : 0) - 9.80665 + drag;
            if (tr.tApogee < 0 && tb > 1 && tr.v <= 0) { tr.tApogee = t; tr.hApogee = tr.h; }
            if (tr.tApogee > 0 && !tr.drogue && t >= tr.tApogee + cfg.drogue_delay_s) tr.drogue = true;
            if (tr.drogue) {   // canopy: relax towards terminal velocity
                double target = (tr.main ? -MAIN_V : -DROGUE_V);
                a = (target - tr.v) * 2.0;
                if (a < -9.80665) a = -9.80665;   // cannot fall faster than free fall
            }
            if (tr.drogue && !tr.main && tr.h <= cfg.main_alt_m) { tr.main = true; tr.tMainOpen = t; }
            tr.v += a * dt;
            tr.h += tr.v * dt;
            if (tr.h <= 0 && tr.tApogee > 0) { tr.h = 0; tr.v = 0; a = 0; tr.landed = true; }
        }
        tr.a = a;

        // ---- IMU: specific force along the tilted body, plus noise ----
        double f = a + 9.80665;   // specific force (m/s^2) along the rocket axis while it points up
        bool boosting = tr.launched && t - tr.tLaunch < BURN_S;
        bool underCanopy = tr.drogue && !tr.landed;
        float fz = (float)(f / 9.80665);
        float acc[3] = {0, fz * st, fz * ct};   // tilt about body X
        float gyr[3] = {GYRO_BIAS[0], GYRO_BIAS[1], GYRO_BIAS[2]};
        float vib = boosting ? 0.4f : 0.004f;
        for (int i = 0; i < 3; i++) { acc[i] += gauss(vib); gyr[i] += gauss(boosting ? 3.0f : 0.1f); }
        if (underCanopy) {   // swinging under the chute
            acc[0] += 0.6f * sinf(t * 4.0f);
            acc[1] += 0.4f * sinf(t * 3.1f);
            gyr[0] += 40.0f * cosf(t * 4.0f);
            gyr[1] += 25.0f * cosf(t * 3.1f);
        }
        if (uni() < 0.002f) acc[uni() < 0.5f ? 0 : 2] += 12.0f;   // single-sample spikes
        if (uni() < 0.002f) gyr[1] += 400.0f;
        if (tr.landed) { acc[0] = 0.98f + gauss(0.004f); acc[1] = gauss(0.004f); acc[2] = 0.15f + gauss(0.004f); }  // lying on its side

        est.updateImu(t_ms, (float)dt, acc, gyr);

        // ---- barometer at 25 Hz with IIR-like lag, noise and a boost glitch ----
        if (step % 20 == 0) {
            float p = heightToPressure((float)tr.h, 101325.0f, airTempC);
            baroLagged += (p - baroLagged) * (0.04f / (0.04f + 0.6f));   // ~0.6 s IIR lag
            float meas = baroLagged + gauss(3.0f);
            if (tr.launched && t - tr.tLaunch > 1.5 && t - tr.tLaunch < 2.0) meas -= 2500.0f;   // shock glitch
            est.updateBaro(t_ms, meas);
        }

        if (est.snap().state == STATE_TOUCHDOWN && tr.landed && t > tr.tLaunch + cfg.main_backup_s + 5) break;
    }

    const EstimatorSnapshot &s = est.snap();
    printf("\nTruth: liftoff %.2f s, apogee %.1f m at %.2f s, main opened %.2f s\n", tr.tLaunch, tr.hApogee, tr.tApogee,
           tr.tMainOpen);
    printf("Estimate: max height %.1f m, max velocity %.1f m/s, IMU clips %u, baro rejects %u\n\n", s.max_h, s.max_v,
           s.imu_clips, s.baro_rejects);

    const Logged *ap0 = find(EVT_APOGEE);
    float apErr = ap0 ? (float)((ap0->h - tr.hApogee) / tr.hApogee * 100.0) : 999.0f;
    printf("Apogee error %+.2f %%\n\n", apErr);
    if (!fullChecks) return apErr;

    printf("Checks:\n");
    const Logged *cal = find(EVT_CALIBRATED), *lo = find(EVT_LIFTOFF), *ap = find(EVT_APOGEE);
    const Logged *dr = find(EVT_PYRO_DROGUE), *mn = find(EVT_PYRO_MAIN), *drb = find(EVT_PYRO_DROGUE_BACKUP);
    const Logged *mnb = find(EVT_PYRO_MAIN_BACKUP), *td = find(EVT_TOUCHDOWN);
    check(cal && cal->t >= 10000 && cal->t < 12000, "calibration finishes after ~10 s of stillness");
    check(cal && fabsf(cal->h - 101325.0f) < 20, "ground pressure p0 within 20 Pa");
    float gb = fabsf(s.gyro_bias[0] - GYRO_BIAS[0]) + fabsf(s.gyro_bias[1] - GYRO_BIAS[1]) + fabsf(s.gyro_bias[2] - GYRO_BIAS[2]);
    check(gb < 0.05f, "gyro bias recovered");
    check(lo && fabs(lo->t / 1000.0 - tr.tLaunch) < 0.05, "liftoff time within 50 ms (start of the sustained run)");
    check(ap && fabs(ap->t / 1000.0 - tr.tApogee) < 1.5, "apogee detected within 1.5 s");
    check(ap && fabs(ap->h - tr.hApogee) / tr.hApogee < 0.03, "apogee height within 3 %");
    check(dr && ap && fabs((dr->t - ap->t) / 1000.0 - cfg.drogue_delay_s) < 0.35, "drogue event = apogee + delay");
    check(mn && mn->h <= cfg.main_alt_m && mn->h > cfg.main_alt_m - 10, "main event at the main altitude (estimate)");
    check(mn && fabs(mn->t / 1000.0 - tr.tMainOpen) < 3.0, "main event within 3 s of truth crossing 150 m");
    check(drb && fabs((drb->t - lo->t) / 1000.0 - cfg.drogue_backup_s) < 0.01, "drogue backup = launch + 20 s");
    check(mnb && fabs((mnb->t - lo->t) / 1000.0 - cfg.main_backup_s) < 0.01, "main backup = launch + 90 s");
    check(td != nullptr, "touchdown detected");
    check(s.state == STATE_TOUCHDOWN, "ends in TOUCHDOWN");
    printf("\n");
    return apErr;
}

int main() {
    runFlight("Standard day: 15 C, no pad temperature set", 15.0f, NAN, true);
    float fixed = runFlight("Cold day: 0 C, pad temperature set to 0 C", 0.0f, 0.0f, true);
    float raw = runFlight("Cold day: 0 C, pad temperature NOT set (reference)", 0.0f, NAN, false);
    printf("Temperature correction checks:\n");
    check(raw > 4.0f, "uncorrected, a 0 C day overreads apogee by more than 4 %");
    check(fabsf(fixed) < 1.5f, "corrected, the 0 C day apogee is within 1.5 %");

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
