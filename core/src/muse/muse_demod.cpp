// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/muse/muse_dsp.h"
#include "dect2/muse/muse_proto.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2::muse {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRoll = 0.1;

// Four-quadrant arctangent from an odd polynomial, good to about 1e-5 rad and free of library calls
inline float fastAtan2(float y, float x) {
    const float ax = std::fabs(x), ay = std::fabs(y);
    const float r = std::min(ax, ay) / (std::max(ax, ay) + 1e-30f), s = r * r;
    float a = r * (0.99997726f + s * (-0.33262347f + s * (0.19354346f + s * (-0.11643287f + s * (0.05265332f - s * 0.01172120f)))));
    a = ay > ax ? 1.57079632679f - a : a;
    a = x < 0 ? 3.14159265359f - a : a;
    return y < 0 ? -a : a;
}

} // namespace

double rrcPulse(double t) {
    const double b = kRoll;
    if (std::fabs(t) < 1e-9) return 1 - b + 4 * b / kPi;
    if (std::fabs(std::fabs(t) - 1 / (4 * b)) < 1e-9)
        return b / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * b)) + (1 - 2 / kPi) * std::cos(kPi / (4 * b)));
    return (std::sin(kPi * t * (1 - b)) + 4 * b * t * std::cos(kPi * t * (1 + b))) / (kPi * t * (1 - 16 * b * b * t * t));
}

void FmDemod::Fir::set(std::vector<float> t) {
    taps = std::move(t);
    buf.assign(taps.size() - 1, 0.0f);
}

// Symmetric taps; the loop order lets the compiler vectorise over the samples
void FmDemod::Fir::run(const float* in, size_t n, float* out) {
    const size_t h = taps.size() - 1;
    buf.resize(h + n);
    std::memcpy(buf.data() + h, in, n * sizeof(float));
    std::fill(out, out + n, 0.0f);
    for (size_t k = 0; k < taps.size(); k++) {
        const float c = taps[k];
        const float* s = buf.data() + k;
        for (size_t i = 0; i < n; i++) out[i] += c * s[i];
    }
    std::memmove(buf.data(), buf.data() + n, h * sizeof(float));
    buf.resize(h);
}

void FmDemod::configure(double sampleRate, double deviationHz) {
    fs_ = sampleRate;
    scale_ = (float)(112.0 / deviationHz * fs_ / (2 * kPi));
    ncoPhase_ = 0;
    lastI_ = lastQ_ = 0;

    // channel filter: Hamming windowed sinc
    const double fc = std::min(12e6, 0.45 * fs_) / fs_;
    std::vector<float> lp(41);
    double sum = 0;
    for (int i = 0; i < 41; i++) {
        const int m = i - 20;
        const double s = m ? std::sin(2 * kPi * fc * m) / (kPi * m) : 2 * fc;
        lp[i] = (float)(s * (0.54 + 0.46 * std::cos(kPi * m / 20.0)));
        sum += lp[i];
    }
    for (float& v : lp) v = (float)(v / sum);
    lpI_.set(lp);
    lpQ_.set(lp);

    // receive root raised cosine, with the droop of the sample-to-sample phase difference (sinc(f/fs)) taken out
    const int half = (int)std::ceil(16 * fs_ / kSymRate);
    const double f1 = (1 - kRoll) * kSymRate / 2, f2 = (1 + kRoll) * kSymRate / 2;
    const int steps = 4000;
    const double df = f2 / steps;
    std::vector<float> rx(2 * half + 1);
    sum = 0;
    for (int m = 0; m <= half; m++) {
        double acc = 0;
        for (int j = 0; j < steps; j++) {
            const double f = (j + 0.5) * df;
            const double h = f <= f1 ? 1.0 : std::cos(kPi / (2 * kRoll * kSymRate) * (f - f1));
            const double x = kPi * f / fs_;
            acc += h * x / std::sin(x) * std::cos(2 * kPi * f * m / fs_);
        }
        const double w = 0.5 + 0.5 * std::cos(kPi * m / (half + 1.0));
        const float v = (float)(acc * 2 * df / fs_ * std::sqrt(w));
        rx[half + m] = rx[half - m] = v;
    }
    for (float v : rx) sum += v;
    for (float& v : rx) v = (float)(v / sum);
    rx_.set(rx);
}

void FmDemod::process(const cf32* x, size_t n, std::vector<float>& out) {
    constexpr size_t kBlock = 4096;
    while (n) {
        const size_t m = std::min(n, kBlock);
        i_.resize(m); q_.resize(m); fi_.resize(m); fq_.resize(m); d_.resize(m);
        if (offset_ != 0) {
            const double step = -2 * kPi * offset_ / fs_;
            double c = std::cos(ncoPhase_), s = std::sin(ncoPhase_);
            const double cs = std::cos(step), ss = std::sin(step);
            for (size_t k = 0; k < m; k++) {
                const float a = x[k].real(), b = x[k].imag();
                i_[k] = a * (float)c - b * (float)s;
                q_[k] = a * (float)s + b * (float)c;
                const double nc = c * cs - s * ss;
                s = c * ss + s * cs;
                c = nc;
            }
            ncoPhase_ = std::remainder(ncoPhase_ + step * (double)m, 2 * kPi);
        } else {
            for (size_t k = 0; k < m; k++) { i_[k] = x[k].real(); q_[k] = x[k].imag(); }
        }
        lpI_.run(i_.data(), m, fi_.data());
        lpQ_.run(q_.data(), m, fq_.data());
        d_[0] = fastAtan2(fq_[0] * lastI_ - fi_[0] * lastQ_, fi_[0] * lastI_ + fq_[0] * lastQ_) * scale_ + 128;
        for (size_t k = 1; k < m; k++)
            d_[k] = fastAtan2(fq_[k] * fi_[k - 1] - fi_[k] * fq_[k - 1], fi_[k] * fi_[k - 1] + fq_[k] * fq_[k - 1]) * scale_ + 128;
        lastI_ = fi_[m - 1];
        lastQ_ = fq_[m - 1];
        const size_t o = out.size();
        out.resize(o + m);
        rx_.run(d_.data(), m, out.data() + o);
        x += m;
        n -= m;
    }
}

} // namespace dect2::muse
