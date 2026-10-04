// Small signal-conditioning helpers used before the Kalman filter (RocketLoggerV2.md 3.4).
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

// Rolling mean / variance over the last N samples.
template <int N>
class RollingStats {
public:
    void reset() { n_ = 0; head_ = 0; sum_ = 0; sumSq_ = 0; }
    void add(float x) {
        if (n_ == N) {
            float old = buf_[head_];
            sum_ -= old;
            sumSq_ -= (double)old * old;
        } else {
            n_++;
        }
        buf_[head_] = x;
        head_ = (head_ + 1) % N;
        sum_ += x;
        sumSq_ += (double)x * x;
    }
    int count() const { return n_; }
    bool full() const { return n_ == N; }
    float mean() const { return n_ ? (float)(sum_ / n_) : 0.0f; }
    float var() const {
        if (n_ < 2) return 0.0f;
        double m = sum_ / n_;
        double v = sumSq_ / n_ - m * m;
        return v > 0 ? (float)v : 0.0f;
    }
    float stddev() const { return sqrtf(var()); }

private:
    float buf_[N];
    int n_ = 0, head_ = 0;
    double sum_ = 0, sumSq_ = 0;
};

// +-3 sigma spike clipper for one channel. The raw value always feeds the
// statistics, so a real step (liftoff, ejection) is only clipped for a sample or
// two while the window catches up; an isolated spike is clipped to the band.
// `floor` stops the band collapsing to nothing when the sensor sits still.
template <int N>
class SpikeClipper {
public:
    explicit SpikeClipper(float floor = 0) : floor_(floor) {}
    void setFloor(float f) { floor_ = f; }
    void reset() { stats_.reset(); }
    // Returns the cleaned value; *clipped is set when the sample was outside the band.
    float apply(float x, bool *clipped) {
        float out = x;
        *clipped = false;
        if (stats_.full()) {
            float m = stats_.mean();
            float band = 3.0f * stats_.stddev();
            if (band < floor_) band = floor_;
            if (x > m + band) { out = m + band; *clipped = true; }
            else if (x < m - band) { out = m - band; *clipped = true; }
        }
        stats_.add(x);
        return out;
    }

private:
    RollingStats<N> stats_;
    float floor_;
};

// Running median of the last N samples (N small and odd).
template <int N>
class MedianFilter {
public:
    void reset() { n_ = 0; head_ = 0; }
    float add(float x) {
        buf_[head_] = x;
        head_ = (head_ + 1) % N;
        if (n_ < N) n_++;
        float tmp[N];
        memcpy(tmp, buf_, sizeof(float) * n_);
        for (int i = 1; i < n_; i++) {             // insertion sort, N is tiny
            float k = tmp[i];
            int j = i - 1;
            while (j >= 0 && tmp[j] > k) { tmp[j + 1] = tmp[j]; j--; }
            tmp[j + 1] = k;
        }
        return tmp[n_ / 2];
    }

private:
    float buf_[N];
    int n_ = 0, head_ = 0;
};

// Standard-atmosphere height (m) of pressure p relative to reference pressure p0.
static inline float pressureToHeight(float p, float p0) {
    return 44330.0f * (1.0f - powf(p / p0, 0.190295f));
}
