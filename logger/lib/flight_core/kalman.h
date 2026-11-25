// Vertical Kalman filter, state x = [h, v, a_bias] (RocketLoggerV2.md 3.5, CATS Vega model).
// Prediction is driven by the measured vertical acceleration (tilt-compensated,
// gravity removed); the barometric height is the only measurement.
#pragma once
#include <math.h>

class AltitudeKF {
public:
    void init(float h0) {
        x_[0] = h0; x_[1] = 0; x_[2] = 0;
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) P_[i][j] = 0;
        P_[0][0] = 1.0f; P_[1][1] = 0.1f; P_[2][2] = 0.25f;
    }

    // u: measured vertical acceleration (m/s^2); sigmaA: its noise (m/s^2 per sqrt(Hz));
    // sigmaB: bias random walk (m/s^2 per sqrt(s)).
    void predict(float dt, float u, float sigmaA, float sigmaB) {
        float a = u - x_[2];
        float dt2 = 0.5f * dt * dt;
        x_[0] += x_[1] * dt + dt2 * a;
        x_[1] += a * dt;

        // F = [[1, dt, -dt2], [0, 1, -dt], [0, 0, 1]]
        float F[3][3] = {{1, dt, -dt2}, {0, 1, -dt}, {0, 0, 1}};
        float FP[3][3], N[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                FP[i][j] = F[i][0] * P_[0][j] + F[i][1] * P_[1][j] + F[i][2] * P_[2][j];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                N[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];

        // Q: continuous white-noise acceleration of spectral density sigmaA^2, so the
        // tuning does not depend on the sample rate
        float q = sigmaA * sigmaA;
        float Q00 = q * dt * dt * dt / 3.0f, Q01 = q * dt * dt / 2.0f, Q11 = q * dt;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                P_[i][j] = N[i][j];
        P_[0][0] += Q00;
        P_[0][1] += Q01;
        P_[1][0] += Q01;
        P_[1][1] += Q11;
        P_[2][2] += sigmaB * sigmaB * dt;
    }

    // Barometric height update with variance R. The sensor's own IIR filter delays
    // the reading by roughly `lag` seconds, so it is modelled as z = h - lag * v
    // (H = [1, -lag, 0]). Rejected (returns false) when the innovation is beyond
    // `gate` standard deviations, unless `force` is set.
    bool update(float z, float R, float gate, bool force, float lag = 0) {
        float H[3] = {1, -lag, 0};
        float PH[3], HP[3];
        for (int i = 0; i < 3; i++) {
            PH[i] = P_[i][0] * H[0] + P_[i][1] * H[1];
            HP[i] = H[0] * P_[0][i] + H[1] * P_[1][i];
        }
        float y = z - (x_[0] * H[0] + x_[1] * H[1]);
        float S = HP[0] * H[0] + HP[1] * H[1] + R;
        lastInnovation_ = y;
        lastInnovationSigma_ = sqrtf(S);
        if (!force && gate > 0 && y * y > gate * gate * S) return false;
        float K[3] = {PH[0] / S, PH[1] / S, PH[2] / S};
        for (int i = 0; i < 3; i++) x_[i] += K[i] * y;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                P_[i][j] -= K[i] * HP[j];
        // keep P symmetric
        for (int i = 0; i < 3; i++)
            for (int j = i + 1; j < 3; j++)
                P_[i][j] = P_[j][i] = 0.5f * (P_[i][j] + P_[j][i]);
        return true;
    }

    // Overwrite the velocity (used when apogee is detected without a usable attitude).
    void setVelocity(float v) { x_[1] = v; P_[1][1] = 1.0f; P_[0][1] = P_[1][0] = 0; P_[1][2] = P_[2][1] = 0; }

    // Move the height reference (used when the ground pressure p0 is re-tracked on the pad).
    void shiftHeight(float dh) { x_[0] += dh; }

    float h() const { return x_[0]; }
    float v() const { return x_[1]; }
    float bias() const { return x_[2]; }
    float innovation() const { return lastInnovation_; }
    float innovationSigma() const { return lastInnovationSigma_; }

private:
    float x_[3] = {0, 0, 0};
    float P_[3][3] = {};
    float lastInnovation_ = 0, lastInnovationSigma_ = 0;
};
