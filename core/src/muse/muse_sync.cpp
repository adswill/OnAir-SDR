// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Line sync: the nine samples of the sync ramp are fitted with level + gain * shape. The gain gives presence and polarity,
// the ramp's middle gives the timing, and the fit residual rejects noise and picture content.

#include "dect2/muse/muse_dsp.h"
#include "dect2/muse/muse_proto.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace dect2::muse {
namespace {

constexpr int kTaps = 12, kPhases = 256, kAcquireLines = 8;
constexpr float kMinGain = 0.35f, kClearGain = 0.55f, kMaxGain = 1.8f, kMaxResidual = 36.0f;

struct Interp {
    float t[kPhases + 1][kTaps];
    Interp() {
        auto bessel = [](double x) {
            double sum = 1, term = 1;
            for (int k = 1; k < 20; k++) { term *= (x / (2 * k)) * (x / (2 * k)); sum += term; }
            return sum;
        };
        for (int p = 0; p <= kPhases; p++) {
            double acc = 0;
            for (int k = 0; k < kTaps; k++) {
                const double u = k - (kTaps / 2 - 1) - (double)p / kPhases;
                const double s = std::fabs(u) < 1e-9 ? 1.0 : std::sin(3.14159265358979323846 * u) / (3.14159265358979323846 * u);
                const double r = u / (kTaps / 2);
                t[p][k] = (float)(s * bessel(5 * std::sqrt(std::max(0.0, 1 - r * r))) / bessel(5));
                acc += t[p][k];
            }
            for (int k = 0; k < kTaps; k++) t[p][k] = (float)(t[p][k] / acc);
        }
    }
};
const Interp& interp() {
    static const Interp i;
    return i;
}

} // namespace

void LineSync::configure(double sampleRate) {
    sps_ = sampleRate / kSymRate;
    nominal_ = sps_ * kCols;
    reset();
}

void LineSync::reset() {
    buf_.assign(16, 128.0f);
    pos_ = 16;
    period_ = nominal_;
    locked_ = frameStarted_ = curClear_ = false;
    row_ = -1;
    consecutive_ = windowLines_ = windowMissed_ = 0;
    lines_ = missed_ = locks_ = reanchors_ = 0;
    frame_.assign(kFrameSamples, 128.0f);
    line_.assign(kCols, 128.0f);
    prev_[0] = prev_[1] = line_;
}

double LineSync::periodErrorPpm() const { return locked_ ? (period_ / nominal_ - 1) * 1e6 : 0; }

float LineSync::at(double t) const {
    long i = (long)t;
    const int p = (int)((t - (double)i) * kPhases + 0.5);
    const float* s = buf_.data() + i - (kTaps / 2 - 1);
    const float* c = interp().t[p];
    float acc = 0;
    for (int k = 0; k < kTaps; k++) acc += c[k] * s[k];
    return acc;
}

LineSync::Edge LineSync::measure(double t) const {
    float x[9], mean = 0, dot = 0, norm = 0;
    for (int k = 0; k < 9; k++) { x[k] = at(t + (k - 4) * sps_); mean += x[k]; }
    mean /= 9;
    for (int k = 0; k < 9; k++) { const float s = syncShape(k + 1); dot += (x[k] - mean) * s; norm += s * s; }
    Edge e;
    e.mid = mean;
    e.gain = dot / norm;
    float r = 0;
    for (int k = 0; k < 9; k++) { const float d = x[k] - mean - e.gain * syncShape(k + 1); r += d * d; }
    e.residual = std::sqrt(r / 9);
    return e;
}

double LineSync::refine(double t, Edge& e) const {
    for (int it = 0; it < 3; it++) {
        e = measure(t);
        if (std::fabs(e.gain) < 0.1f) break;
        float err = 0;
        for (int k = -1; k <= 1; k++) err += at(t + k * sps_) - e.mid - e.gain * 30.0f * (float)k;
        const double d = err / 3 / (30.0f * e.gain);   // symbols late
        t -= std::clamp(d, -1.0, 1.0) * sps_;
    }
    e = measure(t);
    return t;
}

bool LineSync::acquire() {
    const double need = pos_ + (kAcquireLines + 2) * nominal_ + 32;
    if (need >= (double)buf_.size()) return false;
    double best = 0, bestT = -1;
    int bestSign = 1;
    for (double t = pos_ + 8 * sps_; t < pos_ + 8 * sps_ + nominal_; t += sps_ * 0.5) {
        float sum = 0, low = 1e9f;
        int sign = 0, k = 0;
        for (; k < kAcquireLines; k++) {
            const Edge e = measure(t + k * nominal_);
            if (k == 0) sign = e.gain >= 0 ? 1 : -1;
            const float g = e.gain * (float)((k & 1) ? -sign : sign);
            if (g < kMinGain || g > kMaxGain || e.residual > kMaxResidual) break;
            sum += g - e.residual / (float)kSyncStep;
            low = std::min(low, g);
        }
        if (k == kAcquireLines && sum / kAcquireLines > best) { best = sum / kAcquireLines; bestT = t; bestSign = sign; }
    }
    if (bestT < 0 || best < 0.5) { pos_ += kAcquireLines * nominal_; return true; }
    double sk = 0, st = 0, skk = 0, skt = 0;
    for (int k = 0; k < kAcquireLines; k++) {
        Edge e;
        const double t = refine(bestT + k * nominal_, e);
        sk += k; st += t; skk += (double)k * k; skt += k * t;
    }
    const double n = kAcquireLines;
    period_ = std::clamp((n * skt - sk * st) / (n * skk - sk * sk), nominal_ * 0.998, nominal_ * 1.002);
    pos_ = (st - period_ * sk) / n;
    locked_ = true;
    curSign_ = bestSign;
    curClear_ = false;
    row_ = -1;
    frameStarted_ = false;
    consecutive_ = windowLines_ = windowMissed_ = 0;
    locks_++;
    return true;
}

void LineSync::putLine(double from, double to) {
    const double step = (to - from) / kCols;
    for (int c = 0; c < kCols; c++) line_[c] = at(from + (c - kSyncInstant) * step);
    if (row_ >= 0) {
        if (row_ == 0) frameStarted_ = true;
        std::memcpy(frame_.data() + (size_t)row_ * kCols, line_.data(), kCols * sizeof(float));
        if (row_ == kLines - 1 && frameStarted_) {
            frameStarted_ = false;
            if (onFrame) onFrame(frame_.data());
        }
    }
    prev_[0].swap(prev_[1]);
    prev_[1] = line_;
}

bool LineSync::track() {
    const double predicted = pos_ + period_;
    if (predicted + 16 * sps_ + 8 >= (double)buf_.size()) return false;
    double start = predicted;
    float top = -1;
    for (int k = -2; k <= 2; k++) {
        const double t = predicted + k * 0.75 * sps_;
        const Edge e = measure(t);
        const float score = std::fabs(e.gain) - e.residual / (float)kSyncStep;
        if (score > top) { top = score; start = t; }
    }
    Edge e;
    const double t = refine(start, e);
    const float g = std::fabs(e.gain);
    const bool found = g >= kMinGain && g <= kMaxGain && e.residual <= kMaxResidual && std::fabs(t - predicted) <= 2.5 * sps_;
    const double err = found ? t - predicted : 0;
    const double next = predicted + 0.5 * err;
    period_ = std::clamp(period_ + 0.03 * err, nominal_ * 0.998, nominal_ * 1.002);

    putLine(pos_, next);
    pos_ = next;

    const int sign = found ? (e.gain > 0 ? 1 : -1) : -curSign_;
    const bool clear = found && g > kClearGain;
    int row = row_ < 0 ? -1 : (row_ + 1) % kLines;
    // the one pair of equal polarity: this line is row 2
    if (clear && curClear_ && sign < 0 && curSign_ < 0 && row != 2) {
        if (row >= 0) reanchors_++;
        row = 2;
        std::memcpy(frame_.data(), prev_[0].data(), kCols * sizeof(float));
        std::memcpy(frame_.data() + kCols, prev_[1].data(), kCols * sizeof(float));
        frameStarted_ = true;
    }
    row_ = row;
    curSign_ = sign;
    curClear_ = clear;

    lines_++;
    windowLines_++;
    if (found) consecutive_ = 0;
    else { missed_++; consecutive_++; windowMissed_++; }
    if (consecutive_ > 64 || windowMissed_ > 96) {
        locked_ = false;
        row_ = -1;
        frameStarted_ = false;
        if (onLoss) onLoss();
    }
    if (windowLines_ >= 128) windowLines_ = windowMissed_ = 0;
    return true;
}

void LineSync::feed(const float* x, size_t n) {
    while (n) {
        const size_t m = std::min(n, (size_t)65536);
        buf_.insert(buf_.end(), x, x + m);
        x += m;
        n -= m;
        while (locked_ ? track() : acquire()) {}
        const long drop = (long)pos_ - (long)(16 * sps_) - 16;
        if (drop > 0) {
            buf_.erase(buf_.begin(), buf_.begin() + drop);
            pos_ -= (double)drop;
        }
    }
}

} // namespace dect2::muse
