// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The front of the fast single-carrier receivers (xband_rx.cpp, fy3_rx.cpp): a mixer that works on blocks, and the matched filter at any instant.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/common/ring.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace dect2::dsp {

// The matched filter at any instant: 128 sets of taps, one for each 1/128 of a sample, so that the filter runs only where the clock wants a
// value (two a symbol) and the interpolation between the samples is the filter's own
struct StrobeBank {
    typedef float V4f __attribute__((vector_size(16)));
    static constexpr int kPhases = 128;
    std::vector<float> h2;
    int half = 0, len = 0;   // the taps cover the samples i - half + 1 .. i + half
    // tap(t): the filter t samples from its middle; halfLen even. The set that sits on a sample gets a gain of one for white noise.
    template<class F> void design(int halfLen, F&& tap) {
        half = halfLen;
        len = 2 * half;
        h2.assign((size_t)(kPhases * 2 * len), 0.f);
        double e = 0;
        for (int k = 0; k < len; k++) { const double v = tap((double)(k - half + 1)); e += v * v; }
        const double g = 1 / std::sqrt(e);
        for (int p = 0; p < kPhases; p++) for (int k = 0; k < len; k++) {
            float* t = &h2[(size_t)(2 * (p * len + k))];
            t[0] = t[1] = (float)(g * tap(k - half + 1 - (double)p / kPhases));
        }
    }
    // at the sample position q / kPhases
    void at(const cf32* x, int64_t q, float& re, float& im) const {
        const float* xf = reinterpret_cast<const float*>(x + (q >> 7) - half + 1);
        const float* h = &h2[(size_t)((q & (kPhases - 1)) * 2 * len)];
        V4f a = {}, b = {};
        for (int k = 0; k < 2 * len; k += 8) {
            V4f h0, h1, x0, x1;
            std::memcpy(&h0, h + k, 16); std::memcpy(&h1, h + k + 4, 16); std::memcpy(&x0, xf + k, 16); std::memcpy(&x1, xf + k + 4, 16);
            a += h0 * x0; b += h1 * x1;
        }
        a += b;
        re = a[0] + a[2]; im = a[1] + a[3];
    }
    // two strobes at once: the same values as at() gives for each, with twice the sums for the processor to work on side by side
    void at2(const cf32* x, int64_t q0, int64_t q1, float* re0, float* im0, float* re1, float* im1) const {
        const float* u = reinterpret_cast<const float*>(x + (q0 >> 7) - half + 1);
        const float* v = reinterpret_cast<const float*>(x + (q1 >> 7) - half + 1);
        const float* g = &h2[(size_t)((q0 & (kPhases - 1)) * 2 * len)];
        const float* h = &h2[(size_t)((q1 & (kPhases - 1)) * 2 * len)];
        V4f a = {}, b = {}, c = {}, d = {};
        const auto get = [](const float* f) { V4f r; std::memcpy(&r, f, 16); return r; };
        for (int k = 0, n = 2 * len; k < n; k += 8) {
            a += get(g + k) * get(u + k); b += get(g + k + 4) * get(u + k + 4);
            c += get(h + k) * get(v + k); d += get(h + k + 4) * get(v + k + 4);
        }
        a += b; c += d;
        *re0 = a[0] + a[2]; *im0 = a[1] + a[3]; *re1 = c[0] + c[2]; *im1 = c[1] + c[3];
    }
};

// Turns a signal by a steady step (radians a sample): a table of 64 steps, turned by the phase at its start
struct BlockMixer {
    static constexpr int kMix = 64;
    double ph = 0, step = 0;
    float tr[kMix], ti[kMix];
    BlockMixer() { set(0); }   // no turn until told otherwise: a table of zeros would mute a signal that is on the centre already
    void set(double s) {
        step = s;
        for (int k = 0; k < kMix; k++) { tr[k] = (float)std::cos(s * k); ti[k] = (float)std::sin(s * k); }
    }
    void mix(const cf32* x, size_t n, cf32* y) {
        for (size_t i = 0; i < n; i += kMix) {
            const int m = (int)std::min<size_t>(kMix, n - i);
            const float c = (float)std::cos(ph), s = (float)std::sin(ph);
            const float* a = reinterpret_cast<const float*>(x + i);
            float* o = reinterpret_cast<float*>(y + i);
            for (int k = 0; k < m; k++) {
                const float wr = tr[k] * c - ti[k] * s, wi = tr[k] * s + ti[k] * c;
                const float xr = a[2 * k], xi = a[2 * k + 1];
                o[2 * k] = xr * wr - xi * wi; o[2 * k + 1] = xr * wi + xi * wr;
            }
            ph = std::remainder(ph + step * m, 2 * math::kPi);
        }
    }
};
// x turned by e^{j(phase + step k)} into y (which may be x); phase goes on to the next block. For a front end that moves its channel to 0 Hz.
inline void mixBlock(const cf32* x, size_t n, cf32* y, double& phase, double step) {
    if (n < 2 * BlockMixer::kMix) {   // too short to pay for the table
        for (size_t i = 0; i < n; i++) { y[i] = x[i] * cf32((float)std::cos(phase), (float)std::sin(phase)); phase = math::wrapPhase(phase + step); }
        return;
    }
    BlockMixer m;
    m.set(step); m.ph = phase;
    m.mix(x, n, y);
    phase = m.ph;
}

} // namespace dect2::dsp
