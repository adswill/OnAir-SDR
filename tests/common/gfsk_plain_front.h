// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sample-by-sample front end that the DECT and ANT receivers once ran on everything: mixer, low-pass FIR (computed only where an output sample
// needs it), linear interpolation. Its time is the yardstick for what those receivers cost now (core/src/dsp/gfsk_block_front.h).
#pragma once
#include "cpu_time.h"
#include "dect2/common/ring.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/gen_util.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace dect2 {

struct GfskFront {
    static constexpr double kPi = math::kPi;
    std::complex<double> lo{1, 0}, loStep{1, 0};
    int loCount = 0;
    int L = 1;
    std::vector<float> taps, hr, hi;    // the filter, and the last L samples twice (real, imaginary)
    int hp = 0;
    double step = 1;                    // input samples per output sample
    int64_t nIn = 0, outK = 0;          // samples in (the receiver counts them up after input()) and out
    std::complex<float> yF{0, 0};       // the filter output just before the next output sample

    // The filter has lengthPerMsps taps per Msps of input, 15 at least.
    void start(double rate, double offset, double outRate, double lengthPerMsps) {
        lo = 1; loCount = 0;
        loStep = rate > 0 ? std::polar(1.0, -2 * kPi * offset / rate) : std::complex<double>(1, 0);
        step = rate / outRate;
        L = std::max(15, (int)std::ceil(lengthPerMsps * rate / 1e6)) | 1;
        taps.assign((size_t)L, 0.f);
        const double fc = 650e3 / rate;   // the GFSK main lobe (about +-0.7 MHz) passes
        double sum = 0;
        for (int i = 0; i < L; i++) {
            const double m = i - (L - 1) / 2.0;
            const double s = m == 0 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m);
            const double w = 0.54 - 0.46 * std::cos(2 * kPi * i / (L - 1));
            taps[(size_t)i] = (float)(s * w);
            sum += s * w;
        }
        for (float& t : taps) t = (float)(t / sum);
        std::reverse(taps.begin(), taps.end());
        hr.assign((size_t)L * 2, 0.f); hi.assign((size_t)L * 2, 0.f); hp = 0;
        outK = 0; nIn = 0;
        yF = std::complex<float>(0, 0);
    }

    // One input sample; demod(y) is called for each output sample that is ready.
    template <class Demod> __attribute__((always_inline)) void input(float re, float im, Demod&& demod) {
        // the two complex products written out (the same bits as std::complex<double>, without its NaN-recovery call)
        const double lr = lo.real(), li = lo.imag(), sr = loStep.real(), si = loStep.imag();
        const std::complex<double> v((double)re * lr - (double)im * li, (double)re * li + (double)im * lr);
        lo = std::complex<double>(lr * sr - li * si, lr * si + li * sr);
        if (++loCount >= 4096) { lo /= std::abs(lo); loCount = 0; }
        hr[(size_t)hp] = hr[(size_t)(hp + L)] = (float)v.real();
        hi[(size_t)hp] = hi[(size_t)(hp + L)] = (float)v.imag();
        hp = hp + 1 == L ? 0 : hp + 1;
        const int64_t i = nIn;
        double t = outK * step;
        int64_t f = (int64_t)std::floor(t);
        if (i != f && i != f + 1) return;
        float o[2];
        genutil::dot2(taps.data(), hr.data() + hp, hi.data() + hp, L, o);
        const std::complex<float> y(o[0], o[1]);
        for (;;) {
            t = outK * step; f = (int64_t)std::floor(t);
            const float fr = (float)(t - (double)f);
            if (i == f) {
                yF = y;
                if (fr < 1e-6f) { outK++; demod(y); continue; }
                break;
            }
            if (i == f + 1) { outK++; demod(yF * (1 - fr) + y * fr); continue; }
            break;
        }
    }
};

// The CPU time it takes for the samples x
inline double gfskFrontSecs(const std::vector<cf32>& x, double rate, double offset, double outRate, double lengthPerMsps) {
    GfskFront f; f.start(rate, offset, outRate, lengthPerMsps);
    float sum = 0;
    const double t0 = threadCpuSecs();
    for (const cf32& v : x) { f.input(v.real(), v.imag(), [&sum](std::complex<float> y) { sum += y.real(); }); f.nIn++; }
    const double t = threadCpuSecs() - t0;
    static volatile float sink;
    sink = sink + sum;
    return t;
}

} // namespace dect2
