// Madgwick IMU (gyro + accel, no magnetometer) attitude filter (RocketLoggerV2.md 5.1).
// q rotates body-frame vectors into the earth frame (z up). Yaw drifts without a
// magnetometer, which does not matter for tilt or for the vertical acceleration.
#pragma once
#include <math.h>

class Madgwick {
public:
    float q0 = 1, q1 = 0, q2 = 0, q3 = 0;

    // Start level with the measured gravity direction (accel in any unit, at rest).
    void initFromAccel(float ax, float ay, float az) {
        float n = sqrtf(ax * ax + ay * ay + az * az);
        if (n < 1e-6f) { q0 = 1; q1 = q2 = q3 = 0; return; }
        ax /= n; ay /= n; az /= n;
        // shortest rotation taking the measured "up" (a) onto earth z
        float w = 1.0f + az;
        if (w < 1e-6f) { q0 = 0; q1 = 1; q2 = 0; q3 = 0; return; }   // upside down
        q0 = w; q1 = ay; q2 = -ax; q3 = 0;
        normalise();
    }

    // gx..gz in rad/s, ax..az in any consistent unit. beta = 0 integrates the gyro only.
    void update(float gx, float gy, float gz, float ax, float ay, float az, float beta, float dt) {
        float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        float qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
        float qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
        float qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

        float an = sqrtf(ax * ax + ay * ay + az * az);
        if (beta > 0 && an > 1e-6f) {
            ax /= an; ay /= an; az /= an;
            float _2q0 = 2 * q0, _2q1 = 2 * q1, _2q2 = 2 * q2, _2q3 = 2 * q3;
            float _4q0 = 4 * q0, _4q1 = 4 * q1, _4q2 = 4 * q2;
            float _8q1 = 8 * q1, _8q2 = 8 * q2;
            float q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;
            float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
            float s1 = _4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
            float s2 = 4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
            float s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay;
            float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
            if (sn > 1e-9f) {
                qDot1 -= beta * s0 / sn;
                qDot2 -= beta * s1 / sn;
                qDot3 -= beta * s2 / sn;
                qDot4 -= beta * s3 / sn;
            }
        }
        q0 += qDot1 * dt;
        q1 += qDot2 * dt;
        q2 += qDot3 * dt;
        q3 += qDot4 * dt;
        normalise();
    }

    // Earth-frame vertical (z, up) component of a body-frame vector.
    float earthZ(float x, float y, float z) const {
        return 2 * (q1 * q3 - q0 * q2) * x + 2 * (q2 * q3 + q0 * q1) * y + (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * z;
    }

    // Angle (deg) between the body axis `axis` (0=x, 1=y, 2=z) and earth vertical.
    float tiltDeg(int axis) const {
        float c;
        if (axis == 0) c = 2 * (q1 * q3 - q0 * q2);
        else if (axis == 1) c = 2 * (q2 * q3 + q0 * q1);
        else c = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        if (c > 1) c = 1;
        if (c < -1) c = -1;
        return acosf(c) * 57.2957795f;
    }

private:
    void normalise() {
        float n = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        if (n < 1e-9f) { q0 = 1; q1 = q2 = q3 = 0; return; }
        q0 /= n; q1 /= n; q2 /= n; q3 /= n;
    }
};
