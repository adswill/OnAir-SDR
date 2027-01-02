// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/clock_correct.h"
#include "dect2/common/window.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 {

namespace {
// Outputs from position pos on, while the filter stays inside the input. Four side by side: alone, each addition waited for the one before
// it. A value does not depend on which of the four places it is worked out in, so the cutting of the input into blocks does not matter.
struct ClockRun { const float *re, *im, *bank; long avail; double step; cf32* out; };
DECT2_SIMD_BODY size_t clockRunBody(const ClockRun& c, double& posRef) {
    constexpr int T = ClockCorrector::kTaps, P = ClockCorrector::kPhases;
    static_assert(T % 8 == 0, "whole registers");
    const float *R = c.re, *I = c.im, *B = c.bank;
    const auto join = [](const Vec8f& v) { return ((v[0] + v[4]) + (v[1] + v[5])) + ((v[2] + v[6]) + (v[3] + v[7])); };
    double pos = posRef;
    size_t done = 0;
    for (;;) {
        long base[4]; const float* h[4];
        double q = pos;
        int got = 0;
        for (; got < 4; got++) {
            const long i0 = (long)q, b = i0 - (T / 2 - 1);
            if (b + T > c.avail) break;
            base[got] = b;
            h[got] = B + (size_t)((int)((q - (double)i0) * P + 0.5)) * T;
            q += c.step;
        }
        if (got == 4) {
            Vec8f r0 = {}, r1 = {}, r2 = {}, r3 = {}, m0 = {}, m1 = {}, m2 = {}, m3 = {};
            for (int t = 0; t < T; t += 8) {
                Vec8f w, x, y;
                DECT2_VEC_LOAD(w, h[0] + t); DECT2_VEC_LOAD(x, R + base[0] + t); DECT2_VEC_LOAD(y, I + base[0] + t); r0 += x * w; m0 += y * w;
                DECT2_VEC_LOAD(w, h[1] + t); DECT2_VEC_LOAD(x, R + base[1] + t); DECT2_VEC_LOAD(y, I + base[1] + t); r1 += x * w; m1 += y * w;
                DECT2_VEC_LOAD(w, h[2] + t); DECT2_VEC_LOAD(x, R + base[2] + t); DECT2_VEC_LOAD(y, I + base[2] + t); r2 += x * w; m2 += y * w;
                DECT2_VEC_LOAD(w, h[3] + t); DECT2_VEC_LOAD(x, R + base[3] + t); DECT2_VEC_LOAD(y, I + base[3] + t); r3 += x * w; m3 += y * w;
            }
            c.out[done] = cf32(join(r0), join(m0)); c.out[done + 1] = cf32(join(r1), join(m1));
            c.out[done + 2] = cf32(join(r2), join(m2)); c.out[done + 3] = cf32(join(r3), join(m3));
        } else {
            for (int k = 0; k < got; k++) {
                Vec8f r = {}, m = {};
                for (int t = 0; t < T; t += 8) {
                    Vec8f w, x, y;
                    DECT2_VEC_LOAD(w, h[k] + t); DECT2_VEC_LOAD(x, R + base[k] + t); DECT2_VEC_LOAD(y, I + base[k] + t); r += x * w; m += y * w;
                }
                c.out[done + (size_t)k] = cf32(join(r), join(m));
            }
        }
        done += (size_t)got;
        pos = q;
        if (got < 4) break;
    }
    posRef = pos;
    return done;
}
DECT2_AVX2_DISPATCH(size_t, clockRun, (const ClockRun& c, double& pos), (c, pos))
} // namespace

ClockCorrector::ClockCorrector() {
    // Kaiser-windowed sinc, cut-off at half the rate: the signals it serves fill at most 0.42 of it on each side (a T2 8 MHz channel at
    // 64/7 Msps), so the images of the fractional delay start at 0.58 and the window only has to reach from 0.42 to 0.58.
    constexpr int half = kTaps / 2;
    const double beta = 7.0, i0b = window::besselI0(beta);
    bank_.assign((size_t)(kPhases + 1) * kTaps, 0.f);
    for (int p = 0; p <= kPhases; p++) {
        const double tau = (double)p / kPhases;
        double t[kTaps], sum = 0;
        for (int k = 0; k < kTaps; k++) {
            const double x = (k - (half - 1)) - tau;
            const double r = x / (half + 0.5);
            const double w = std::fabs(r) < 1 ? window::besselI0(beta * std::sqrt(1.0 - r * r)) / i0b : 0.0;
            t[k] = (x == 0 ? 1.0 : std::sin(M_PI * x) / (M_PI * x)) * w;
            sum += t[k];
        }
        for (int k = 0; k < kTaps; k++) bank_[(size_t)p * kTaps + k] = (float)(t[k] / sum);
    }
    prime(nullptr, 0);
}

void ClockCorrector::prime(const cf32* hist, size_t n) {
    const size_t need = kTaps / 2;
    const size_t pad = n < need ? need - n : 0;
    re_.assign(pad, 0.f); im_.assign(pad, 0.f);
    for (size_t i = 0; i < n; i++) { re_.push_back(hist[i].real()); im_.push_back(hist[i].imag()); }
    pos_ = (double)re_.size();
}

void ClockCorrector::process(const cf32* in, size_t n, std::vector<cf32>& out) {
    if (!n) return;
    const size_t old = re_.size();
    re_.resize(old + n); im_.resize(old + n);
    for (size_t i = 0; i < n; i++) { re_[old + i] = in[i].real(); im_[old + i] = in[i].imag(); }
    // as many outputs as the input can give, and a few to spare for the rounding of the position; cut to the true number below
    const size_t had = out.size();
    out.resize(had + (size_t)(std::max(0.0, (double)re_.size() - pos_) / step_) + 4);
    double pos = pos_;
    out.resize(had + clockRun({re_.data(), im_.data(), bank_.data(), (long)re_.size(), step_, out.data() + had}, pos));
    const long keepFrom = (long)pos - (kTaps / 2 - 1);
    if (keepFrom > 4096) {
        re_.erase(re_.begin(), re_.begin() + keepFrom);
        im_.erase(im_.begin(), im_.begin() + keepFrom);
        pos -= (double)keepFrom;
    }
    pos_ = pos;
}

} // namespace dect2
