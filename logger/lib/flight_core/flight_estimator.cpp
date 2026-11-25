#include "flight_estimator.h"
#include <math.h>

static const float DEG2RAD = 0.01745329252f;

// Stillness thresholds over the ~0.3-0.5 s window. Loose enough for a rocket rocking on the
// rail in wind (flight 1: 1.7 dps roll wobble, 0.03 g); the averages over 10 s still settle.
static const float STILL_ACC_STD_G = 0.05f;
static const float STILL_GYRO_STD_DPS = 3.0f;
// Pad tracking: gravity direction may turn at most this much per second (slow-rotation guard)
static const float TRACK_MAX_TURN_DEG_S = 0.3f;

static float dot3(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static float norm3(const float a[3]) { return sqrtf(dot3(a, a)); }

void FlightEstimator::begin(const FlightConfig &cfg, EventFn fn, void *ctx) {
    cfg_ = cfg;
    fn_ = fn;
    ctx_ = ctx;
    for (int i = 0; i < 3; i++) {
        clipA_[i].setFloor(0.5f);    // g
        clipG_[i].setFloor(50.0f);   // dps
    }
    s_ = EstimatorSnapshot();
    s_.pad_temp_c = padTempC_;
    s_.baro_scale = baroScale_;
    resetCalibration(0);
}

bool FlightEstimator::setPadTempC(float c) {
    if (inFlight()) return false;
    if (!(c == c)) c = 15.0f;                 // NaN: standard atmosphere
    if (c < -40.0f) c = -40.0f;
    if (c > 60.0f) c = 60.0f;
    padTempC_ = c;
    baroScale_ = (c + 273.15f) / 288.15f;
    s_.pad_temp_c = padTempC_;
    s_.baro_scale = baroScale_;
    return true;
}

void FlightEstimator::setNoseAxis(const float n[3]) {
    float m = norm3(n);
    if (!(m > 0.5f && m < 1.5f)) return;   // not a plausible unit vector: keep the current one
    for (int i = 0; i < 3; i++) nose_[i] = n[i] / m;
}

void FlightEstimator::emit(uint32_t t_ms, uint8_t code, uint8_t a, uint8_t b) {
    if (!fn_) return;
    FlightEvent e;
    e.t_ms = t_ms;
    e.code = code;
    e.a = a;
    e.b = b;
    e.h = s_.h;
    e.v = s_.v;
    if (code == EVT_APOGEE) e.h = s_.max_h;
    if (code == EVT_CALIBRATED) e.h = s_.p0;
    fn_(e, ctx_);
}

void FlightEstimator::setState(uint8_t st, uint32_t t_ms) {
    uint8_t old = s_.state;
    s_.state = st;
    s_.state_since_ms = t_ms;
    emit(t_ms, EVT_STATE_CHANGE, st, old);
}

void FlightEstimator::resetCalibration(uint32_t t_ms) {
    (void)t_ms;
    calStart_ = 0;
    calN_ = calPN_ = calHgN_ = 0;
    calP_ = 0;
    for (int i = 0; i < 3; i++) calGyro_[i] = calAcc_[i] = calHg_[i] = 0;
    s_.cal_progress = 0;
}

void FlightEstimator::finishCalibration(uint32_t t_ms) {
    for (int i = 0; i < 3; i++) s_.gyro_bias[i] = (float)(calGyro_[i] / calN_);
    att_.initFromAccel((float)(calAcc_[0] / calN_), (float)(calAcc_[1] / calN_), (float)(calAcc_[2] / calN_));
    s_.p0 = calPN_ ? (float)(calP_ / calPN_) : 0.0f;
    // ADXL375 re-zero: on the pad both chips feel the same gravity, and the IMU's offsets are
    // far smaller and steadier, so the difference is the ADXL375's offset drift since the bench.
    s_.highg_zero_ok = false;
    for (int i = 0; i < 3; i++) s_.highg_zero[i] = 0;
    if (calHgN_ > 100) {
        float z[3];
        bool ok = true;
        for (int i = 0; i < 3; i++) {
            z[i] = (float)(calAcc_[i] / calN_ - calHg_[i] / calHgN_);
            if (fabsf(z[i]) > highgZeroMaxG) ok = false;
        }
        if (ok) {
            for (int i = 0; i < 3; i++) s_.highg_zero[i] = z[i];
            s_.highg_zero_ok = true;
        }
    }
    dirRefMs_ = 0;
    dirSteady_ = false;
    kf_.init(0);
    s_.h = s_.v = s_.bias = 0;
    s_.baro_h = 0;
    s_.cal_progress = 1;
    baroRejectRun_ = 0;
    emit(t_ms, EVT_CALIBRATED);
    setState(STATE_READY, t_ms);
}

bool FlightEstimator::recalibrate(uint32_t t_ms) {
    if (inFlight()) return false;
    s_.liftoff_ms = 0;
    s_.max_h = s_.max_v = 0;
    s_.pyro_fired = 0;
    s_.att_lost = s_.roll_clip = s_.fused = false;
    s_.h = s_.v = s_.bias = 0;
    liftoffCand_ = burnoutCand_ = apogeeCand_ = 0;
    apogee_ms_ = stillSince_ = slowSince_ = 0;
    resetCalibration(t_ms);
    if (s_.state != STATE_CALIBRATION) setState(STATE_CALIBRATION, t_ms);
    return true;
}

void FlightEstimator::updateImu(uint32_t t_ms, float dt, const float accG[3], const float gyroDps[3]) {
    ImuInput in;
    for (int i = 0; i < 3; i++) { in.acc[i] = accG[i]; in.gyro[i] = gyroDps[i]; in.highg[i] = 0; }
    in.accClip = in.gyroClip = in.highgValid = in.highgClip = false;
    updateImu(t_ms, dt, in);
}

void FlightEstimator::updateImu(uint32_t t_ms, float dt, const ImuInput &in) {
    if (dt <= 0 || dt > 0.1f) dt = 0.002f;
    s_.t_ms = t_ms;

    // 0. specific force: the IMU, or the ADXL375 (re-zeroed on the pad) above the IMU's range.
    //    A clipped IMU vector is wrong on every axis, not just the clipped one, because the
    //    calibration's cross-axis terms multiply the clipped value.
    float hg[3];
    for (int i = 0; i < 3; i++) hg[i] = in.highg[i] + s_.highg_zero[i];
    bool hgUsable = in.highgValid && !in.highgClip;
    float accIn[3];
    float lsmN = norm3(in.acc);
    float w = 0;                                   // weight of the ADXL375
    if (hgUsable) {
        if (in.accClip || lsmN >= fuseHiG) w = 1;
        else if (lsmN > fuseLoG) w = (lsmN - fuseLoG) / (fuseHiG - fuseLoG);
    }
    for (int i = 0; i < 3; i++) accIn[i] = (1 - w) * in.acc[i] + w * hg[i];
    s_.fused = w > 0;

    // 1. +-3 sigma spike clipping (raw values are logged separately by the caller)
    bool anyClip = false;
    for (int i = 0; i < 3; i++) {
        bool ca, cg;
        cleanAcc_[i] = clipA_[i].apply(accIn[i], &ca);
        cleanGyro_[i] = clipG_[i].apply(in.gyro[i], &cg) - s_.gyro_bias[i];
        if (ca) s_.imu_clips++;
        if (cg) s_.imu_clips++;
        anyClip |= ca || cg;
    }
    float accNorm = norm3(cleanAcc_);
    lastAccNorm_ = accNorm;

    // 2. stillness detector on the spread of the signals (so the gyro bias does not
    //    matter); clipped spikes are left out so one glitch does not reset it
    if (!anyClip) {
        stillAcc_.add(accNorm);
        for (int i = 0; i < 3; i++) stillGyro_[i].add(cleanGyro_[i]);
    }
    bool gyroStill = true;
    for (int i = 0; i < 3; i++)
        if (stillGyro_[i].stddev() > STILL_GYRO_STD_DPS) gyroStill = false;
    s_.still = stillAcc_.full() && stillAcc_.stddev() < STILL_ACC_STD_G && gyroStill;

    // Backup timers run from liftoff whatever the state
    if (s_.liftoff_ms) {
        uint32_t since = t_ms - s_.liftoff_ms;
        if (cfg_.drogue_backup_s > 0 && !(s_.pyro_fired & 4) && since >= (uint32_t)(cfg_.drogue_backup_s * 1000)) {
            s_.pyro_fired |= 4;
            emit(t_ms, EVT_PYRO_DROGUE_BACKUP, (s_.pyro_fired & 1) ? 1 : 0);
        }
        if (cfg_.main_backup_s > 0 && !(s_.pyro_fired & 8) && since >= (uint32_t)(cfg_.main_backup_s * 1000)) {
            s_.pyro_fired |= 8;
            emit(t_ms, EVT_PYRO_MAIN_BACKUP, (s_.pyro_fired & 2) ? 1 : 0);
        }
    }

    if (s_.state == STATE_CALIBRATION) {
        if (s_.still) {
            if (!calStart_) calStart_ = t_ms;
            if (anyClip) return;   // keep spikes out of the averages
            for (int i = 0; i < 3; i++) {
                calGyro_[i] += cleanGyro_[i];   // bias is still 0 here
                calAcc_[i] += cleanAcc_[i];
            }
            calN_++;
            if (hgUsable) {
                for (int i = 0; i < 3; i++) calHg_[i] += in.highg[i];
                calHgN_++;
            }
            s_.cal_progress = (float)(t_ms - calStart_) / calStillMs;
            if (s_.cal_progress > 1) s_.cal_progress = 1;
            if (t_ms - calStart_ >= calStillMs && calN_ > 100) finishCalibration(t_ms);
        } else if (calStart_) {
            resetCalibration(t_ms);
        }
        return;
    }
    if (s_.state == STATE_TOUCHDOWN) return;   // estimate frozen after landing

    bool ground = s_.state == STATE_READY;

    // 2b. on the pad, keep following gyro bias and ADXL375 offset drift (the board warms up
    //     after power-on: flight 1 went 12 -> 24 C between calibration and liftoff). Only
    //     while still and while the gravity direction is not turning, so a slow steady
    //     rotation is never mistaken for bias.
    if (ground) {
        float m = accNorm > 1e-3f ? accNorm : 1;
        float a1 = dt / 0.5f;
        for (int i = 0; i < 3; i++) dirFast_[i] += (cleanAcc_[i] / m - dirFast_[i]) * (a1 > 1 ? 1 : a1);
        if (!s_.still) {
            dirRefMs_ = 0;
            dirSteady_ = false;
        } else if (!dirRefMs_) {
            dirRefMs_ = t_ms;
            for (int i = 0; i < 3; i++) dirRef_[i] = dirFast_[i];
        } else if (t_ms - dirRefMs_ >= 1000) {
            float c = dot3(dirFast_, dirRef_) / (norm3(dirFast_) * norm3(dirRef_) + 1e-9f);
            if (c > 1) c = 1;
            float turn = acosf(c) * 57.2957795f / ((t_ms - dirRefMs_) / 1000.0f);
            dirSteady_ = turn < TRACK_MAX_TURN_DEG_S;
            dirRefMs_ = t_ms;
            for (int i = 0; i < 3; i++) dirRef_[i] = dirFast_[i];
        }
        if (s_.still && dirSteady_ && !anyClip) {
            float kg = dt / gyroTrackTauS, kh = dt / highgTrackTauS;
            for (int i = 0; i < 3; i++) s_.gyro_bias[i] += cleanGyro_[i] * kg;   // cleanGyro is the residual
            if (hgUsable && !in.accClip && s_.highg_zero_ok) {
                for (int i = 0; i < 3; i++) {
                    float z = s_.highg_zero[i] + (in.acc[i] - hg[i]) * kh;
                    if (fabsf(z) <= highgZeroMaxG) s_.highg_zero[i] = z;
                }
            }
        }
    }

    // 3. attitude: accelerometer correction only while sitting on the pad
    float beta = (ground && fabsf(accNorm - 1.0f) < 0.1f) ? 0.05f : 0.0f;
    att_.update(cleanGyro_[0] * DEG2RAD, cleanGyro_[1] * DEG2RAD, cleanGyro_[2] * DEG2RAD,
                cleanAcc_[0], cleanAcc_[1], cleanAcc_[2], beta, dt);
    float noseUp = att_.earthZ(nose_[0], nose_[1], nose_[2]);
    s_.tilt_deg = acosf(noseUp > 1 ? 1 : (noseUp < -1 ? -1 : noseUp)) * 57.2957795f;

    // 3b. attitude lost? A clipped or very fast pitch/yaw rate (the roll axis alone is tolerated:
    //     roll does not move the nose), or the nose far from vertical, means the integrated
    //     attitude is garbage for the rest of the flight.
    if (inFlight() && !s_.att_lost) {
        float wr = dot3(cleanGyro_, nose_);
        float wp[3] = {cleanGyro_[0] - wr * nose_[0], cleanGyro_[1] - wr * nose_[1], cleanGyro_[2] - wr * nose_[2]};
        uint8_t why = 0;
        if (in.gyroClip && norm3(wp) > 0.8f * lostRatePerpDps) why = 1;
        else if (norm3(wp) > lostRatePerpDps) why = 1;
        else if (s_.tilt_deg > lostTiltDeg) why = 2;
        if (in.gyroClip && !why) s_.roll_clip = true;
        if (why) {
            s_.att_lost = true;
            lostMs_ = t_ms;
            lowDragSince_ = 0;
            fLp_ = accNorm;
            float c = cosf(s_.tilt_deg * DEG2RAD);
            lostTiltCos_ = c > 0.2f ? c : 0.2f;
            emit(t_ms, EVT_IMU_LOST, why);
        }
    }

    if (s_.att_lost) {
        float k = dt / 0.25f;
        fLp_ += (accNorm - fLp_) * (k > 1 ? 1 : k);
    }

    float accVert;
    if (!s_.att_lost) {
        accVert = (att_.earthZ(cleanAcc_[0], cleanAcc_[1], cleanAcc_[2]) - 1.0f) * GRAVITY;
    } else if (s_.state == STATE_BOOST) {
        // attitude-free boost: thrust acts along the nose, use the tilt from before the loss
        accVert = (dot3(cleanAcc_, nose_) * lostTiltCos_ - 1.0f) * GRAVITY;
    } else {
        // Tumbling, still climbing (COAST only lasts until apogee): the direction is unknown
        // but the drag is not, and it opposes a mostly vertical climb. The tumble also adds
        // rotation to what the accelerometer feels, so this over-brakes; once the estimate
        // reaches zero speed it holds there and the baro leads until the apogee rule fires.
        accVert = s_.v > 0 ? -GRAVITY - accNorm * GRAVITY : 0.0f;
    }
    s_.acc_vert = accVert;

    // 4. Kalman prediction, gain-scheduled by flight phase
    switch (s_.state) {
        case STATE_READY: kf_.predict(dt, accVert, 0.3f, 0.02f); break;
        case STATE_BOOST: kf_.predict(dt, accVert, s_.att_lost ? 20.0f : 2.0f, 0.02f); break;
        case STATE_COAST:
            if (s_.att_lost) kf_.predict(dt, accVert + kf_.bias(), 15.0f, 0.0f);   // tumbling: rough drag model
            else kf_.predict(dt, accVert, 1.0f, 0.02f);
            break;
        default:
            // under canopy the IMU is ignored (swinging corrupts it): constant-velocity model
            kf_.predict(dt, kf_.bias(), 5.0f, 0.0f);   // canopy shock can be several g
            break;
    }
    s_.h = kf_.h();
    s_.v = kf_.v();
    s_.bias = kf_.bias();
    s_.q[0] = att_.q0; s_.q[1] = att_.q1; s_.q[2] = att_.q2; s_.q[3] = att_.q3;
    if (s_.liftoff_ms) {
        if (s_.h > s_.max_h) s_.max_h = s_.h;
        if (s_.v > s_.max_v) s_.max_v = s_.v;
    }

    runFsm(t_ms);
}

void FlightEstimator::updateBaro(uint32_t t_ms, float pressurePa) {
    static const float P0_TRACK_TAU_S = 60.0f;
    if (pressurePa < 10000 || pressurePa > 120000) return;   // not a plausible reading
    float dt = haveBaro_ ? (t_ms - lastBaroMs_) / 1000.0f : 0;
    haveBaro_ = true;
    lastBaroMs_ = t_ms;
    float pm = baroMed_.add(pressurePa);

    if (s_.state == STATE_CALIBRATION) {
        if (calStart_ && s_.still) { calP_ += pm; calPN_++; }
        return;
    }
    if (s_.p0 <= 0) s_.p0 = pm;            // baro appeared after calibration
    if (s_.state == STATE_READY && s_.still && dt > 0 && dt < 1) {
        // follow slow weather drift on the pad so the zero stays at ground level
        s_.p0 += (pm - s_.p0) * (dt / P0_TRACK_TAU_S);
    }
    float z = pressureToHeight(pm, s_.p0) * baroScale_;   // corrected for pad air temperature
    s_.baro_h = z;
    if (s_.state == STATE_TOUCHDOWN) return;

    float sigma;
    switch (s_.state) {
        case STATE_READY: sigma = 0.5f; break;
        case STATE_BOOST: sigma = 100.0f; break;                    // transonic / thrust: barely trusted
        case STATE_COAST:                                           // trusted more as it slows
            sigma = s_.att_lost ? 3.0f + 0.05f * fabsf(s_.v) : 1.0f + 0.1f * fabsf(s_.v);
            break;
        default: sigma = 1.0f; break;                               // descent: baro-led
    }
    bool force = baroRejectRun_ >= 10;
    bool ok = kf_.update(z, sigma * sigma, 3.0f, force, baroLagS);
    if (force) emit(t_ms, EVT_BARO_FORCED);
    if (ok) {
        baroRejectRun_ = 0;
        s_.baro_rejected = false;
    } else {
        baroRejectRun_++;
        s_.baro_rejects++;
        s_.baro_rejected = true;
    }
    s_.h = kf_.h();
    s_.v = kf_.v();
    s_.bias = kf_.bias();
}

void FlightEstimator::runFsm(uint32_t t_ms) {
    const float h = s_.h, v = s_.v;
    switch (s_.state) {
        case STATE_READY:
            if (lastAccNorm_ > cfg_.liftoff_accel_g) {
                if (!liftoffCand_) liftoffCand_ = t_ms;
                if (t_ms - liftoffCand_ >= liftoffHoldMs) {
                    s_.liftoff_ms = liftoffCand_;
                    s_.max_h = h;
                    s_.max_v = v;
                    emit(s_.liftoff_ms, EVT_LIFTOFF);   // time-stamped at the start of the run
                    setState(STATE_BOOST, t_ms);
                }
            } else {
                liftoffCand_ = 0;
            }
            break;

        case STATE_BOOST:
        case STATE_COAST:
            if (s_.state == STATE_BOOST) {
                if (s_.acc_vert < 0) {
                    if (!burnoutCand_) burnoutCand_ = t_ms;
                    if (t_ms - burnoutCand_ >= burnoutHoldMs) { setState(STATE_COAST, t_ms); break; }
                } else {
                    burnoutCand_ = 0;
                }
            }
            if (s_.att_lost) {
                // Tumbling: the velocity estimate is rough, but near apogee a tumbling body
                // feels almost no drag (flight 1: under 0.5 g from T+2.75 s, ~1 g once falling
                // at terminal speed), so a quiet accelerometer marks the top.
                if (s_.state == STATE_COAST && t_ms - lostMs_ >= lostApogeeAfterMs && fLp_ < lostApogeeG) {
                    if (!lowDragSince_) lowDragSince_ = t_ms;
                    if (t_ms - lowDragSince_ >= lostApogeeHoldMs) {
                        apogee_ms_ = lowDragSince_;
                        kf_.setVelocity(0);
                        s_.v = 0;
                        emit(apogee_ms_, EVT_APOGEE);
                        setState(STATE_APOGEE, t_ms);
                    }
                } else {
                    lowDragSince_ = 0;
                }
                break;
            }
            if (t_ms - s_.liftoff_ms >= apogeeLockoutMs && v <= 0) {
                if (!apogeeCand_) apogeeCand_ = t_ms;
                if (t_ms - apogeeCand_ >= apogeeDwellMs) {
                    apogee_ms_ = apogeeCand_;
                    emit(apogee_ms_, EVT_APOGEE);
                    setState(STATE_APOGEE, t_ms);
                }
            } else {
                apogeeCand_ = 0;
            }
            break;

        case STATE_APOGEE:
            if (t_ms - apogee_ms_ >= (uint32_t)(cfg_.drogue_delay_s * 1000)) {
                s_.pyro_fired |= 1;
                emit(t_ms, EVT_PYRO_DROGUE);
                setState(STATE_DROGUE, t_ms);
            }
            break;

        case STATE_DROGUE:
        case STATE_MAIN:
            if (s_.state == STATE_DROGUE && v < 0 && h <= cfg_.main_alt_m) {
                s_.pyro_fired |= 2;
                emit(t_ms, EVT_PYRO_MAIN);
                setState(STATE_MAIN, t_ms);
                break;
            }
            if (s_.still) { if (!stillSince_) stillSince_ = t_ms; }
            else stillSince_ = 0;
            if (fabsf(v) < 1.0f) { if (!slowSince_) slowSince_ = t_ms; }
            else slowSince_ = 0;
            if ((stillSince_ && t_ms - stillSince_ >= touchdownStillMs) ||
                (slowSince_ && t_ms - slowSince_ >= touchdownSlowMs)) {
                emit(t_ms, EVT_TOUCHDOWN);
                setState(STATE_TOUCHDOWN, t_ms);
            }
            break;

        default:
            break;
    }
}
