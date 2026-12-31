// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Front end of the wide GFSK receivers (DECT, ANT), which wait for a burst: mixer, low-pass FIR, linear interpolation. The filter's power is
// worked out at a rate that just holds its band, and the output samples themselves only where the receiver asks for them.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <vector>

namespace dect2 {
namespace gfskvec {

typedef float Vec4f __attribute__((vector_size(16)));

#define GFSK_LOAD(p) ({ V v_; std::memcpy(&v_, (p), sizeof v_); v_; })   // no function: one that returns a vector warns about the ABI in g++
template <class V> DECT2_SIMD_BODY float laneSum(const V& v) {
    float t[sizeof(V) / sizeof(float)], s = 0;
    std::memcpy(t, &v, sizeof v);
    for (float x : t) s += x;
    return s;
}

// x[i] times the phase (tc, ts)[i] times (pr, pi)
DECT2_SIMD_BODY void mixBody(const float* __restrict x, const float* __restrict tc, const float* __restrict ts, float pr, float pi, float* __restrict re, float* __restrict im, int n) {
    for (int i = 0; i < n; i++) {
        const float a = x[2 * i], b = x[2 * i + 1], c = tc[i] * pr - ts[i] * pi, s = tc[i] * pi + ts[i] * pr;
        re[i] = a * c - b * s; im[i] = a * s + b * c;
    }
}
DECT2_AVX2_DISPATCH(inline void, mix, (const float* x, const float* tc, const float* ts, float pr, float pi, float* re, float* im, int n), (x, tc, ts, pr, pi, re, im, n))

// the sum of re^2 + im^2: not finite when a value is not
template <class V> DECT2_SIMD_BODY float energyBody(const float* re, const float* im, int n) {
    constexpr int N = sizeof(V) / sizeof(float);
    V a = {}, b = {};
    int i = 0;
    for (; i + N <= n; i += N) { const V r = GFSK_LOAD(re + i), m = GFSK_LOAD(im + i); a += r * r; b += m * m; }
    float s = laneSum<V>(a + b);
    for (; i < n; i++) s += re[i] * re[i] + im[i] * im[i];
    return s;
}

// The filter with its first tap at the places idx[j]: (or, oi)[j] = the sum of h[t] (re, im)[idx[j] + t] over t < nT. Two places at a time, two
// sums each, so that no sum waits for the one before.
template <class V> DECT2_SIMD_BODY void firAtBody(const float* re, const float* im, const float* h, int nT, const int32_t* idx, float* outRe, float* outIm, int n) {
    constexpr int N = sizeof(V) / sizeof(float);
    for (int j = 0; j < n; j += 2) {
        const int j2 = j + 1 < n ? j + 1 : j;
        const float *r0 = re + idx[j], *i0 = im + idx[j], *r1 = re + idx[j2], *i1 = im + idx[j2];
        V a0 = {}, a1 = {}, b0 = {}, b1 = {}, c0 = {}, c1 = {}, d0 = {}, d1 = {};
        int t = 0;
        for (; t + 2 * N <= nT; t += 2 * N) {
            const V h0 = GFSK_LOAD(h + t), h1 = GFSK_LOAD(h + t + N);
            a0 += GFSK_LOAD(r0 + t) * h0; a1 += GFSK_LOAD(r0 + t + N) * h1;
            b0 += GFSK_LOAD(i0 + t) * h0; b1 += GFSK_LOAD(i0 + t + N) * h1;
            c0 += GFSK_LOAD(r1 + t) * h0; c1 += GFSK_LOAD(r1 + t + N) * h1;
            d0 += GFSK_LOAD(i1 + t) * h0; d1 += GFSK_LOAD(i1 + t + N) * h1;
        }
        float a = laneSum<V>(a0 + a1), b = laneSum<V>(b0 + b1), c = laneSum<V>(c0 + c1), d = laneSum<V>(d0 + d1);
        for (; t < nT; t++) { a += r0[t] * h[t]; b += i0[t] * h[t]; c += r1[t] * h[t]; d += i1[t] * h[t]; }
        outRe[j] = a; outIm[j] = b; outRe[j2] = c; outIm[j2] = d;
    }
}

// Four floats a vector on SSE2 and NEON, eight with AVX2 (g++ splits a vector the processor does not have badly)
#ifdef DECT2_X86_DISPATCH
#define GFSK_DISPATCH(ret, name, params, args) \
    DECT2_AVX2_TARGET inline ret name##Avx2 params { return name##Body<Vec8f> args; } \
    inline ret name params { if (cpuHasAvx2()) return name##Avx2 args; return name##Body<Vec4f> args; }
#else
#define GFSK_DISPATCH(ret, name, params, args) inline ret name params { return name##Body<Vec4f> args; }
#endif
GFSK_DISPATCH(float, energy, (const float* re, const float* im, int n), (re, im, n))
GFSK_DISPATCH(void, firAt, (const float* re, const float* im, const float* h, int nT, const int32_t* idx, float* outRe, float* outIm, int n), (re, im, h, nT, idx, outRe, outIm, n))
#undef GFSK_DISPATCH
#undef GFSK_LOAD

} // namespace gfskvec

struct GfskBlockFront {
    static constexpr int kBlock = 1024;       // input samples a call of take(), at most

    std::complex<double> lo{1, 0}, loStep{1, 0};   // the mixer's phase
    int L = 1;
    std::vector<float> taps;                  // the filter
    double step = 1;                          // input samples per output sample
    int64_t nIn = 0;                          // samples in
    int decim = 1;                            // input samples per power value
    int64_t powers = 0;                       // power values so far: number q belongs to input sample q decim
    std::vector<float> tc, ts;                // the mixer's phase over a block
    std::vector<std::complex<double>> turn;   // ... in double precision: turn[n] takes the phase over n samples
    std::vector<float> br, bi;                // the mixed input; br[0] is input sample `first`
    int64_t first = 0;
    int len = 0, keep = 0;
    std::vector<float> yr, yi;                // filter outputs
    std::vector<int32_t> idx;
    std::vector<cf32> clean;

    // The filter has lengthPerMsps taps per Msps of input, 15 at least. powerRate: at least so many power values a second (or one per input sample);
    // the filter's band has to fit in it. samples() reaches back `history` outputs from the newest input sample.
    void start(double rate, double offset, double outRate, double lengthPerMsps, double powerRate, int history) {
        constexpr double kPi = math::kPi;
        lo = 1; nIn = 0;
        loStep = rate > 0 ? std::polar(1.0, -2 * kPi * offset / rate) : std::complex<double>(1, 0);
        step = rate / outRate;
        L = std::max(15, (int)std::ceil(lengthPerMsps * rate / 1e6)) | 1;
        taps.assign((size_t)L, 0.f);          // symmetric
        const double fc = 650e3 / rate;       // the GFSK main lobe (about +-0.7 MHz) passes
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
        decim = std::max(1, (int)(rate / powerRate));
        powers = 0;
        turn.assign((size_t)kBlock + 1, 1.0);
        for (int i = 1; i <= kBlock; i++) turn[(size_t)i] = i % 64 ? turn[(size_t)i - 1] * loStep : std::polar(1.0, std::arg(loStep) * i);
        tc.resize((size_t)kBlock); ts.resize((size_t)kBlock);
        for (size_t i = 0; i < (size_t)kBlock; i++) { tc[i] = (float)turn[i].real(); ts[i] = (float)turn[i].imag(); }
        keep = (int)std::ceil(history * step) + L + decim;
        br.assign((size_t)(2 * keep + 8 * kBlock), 0.f); bi = br;
        first = -keep; len = keep;            // silence before the first sample
    }

    // n input samples (kBlock at most; one that is not finite counts as 0). Writes the filter's power at every decim-th input sample to pw (room for
    // kBlock values) and returns their number. `power` grows by the power of the input.
    int take(const cf32* x, int n, float* pw, double& power) {
        if (len + n > (int)br.size()) {
            const int drop = len - keep;
            for (auto* v : {&br, &bi}) std::memmove(v->data(), v->data() + drop, (size_t)keep * sizeof(float));
            first += drop; len = keep;
        }
        float *re = br.data() + len, *im = bi.data() + len;
        const float cr = (float)lo.real(), ci = (float)lo.imag();
        gfskvec::mix(reinterpret_cast<const float*>(x), tc.data(), ts.data(), cr, ci, re, im, n);
        const float e = gfskvec::energy(re, im, n);   // the mixer does not change the power
        if (std::isfinite(e)) power += e;
        else {
            clean.assign(x, x + n);
            for (cf32& v : clean) {
                if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = 0;
                power += (double)v.real() * v.real() + (double)v.imag() * v.imag();
            }
            gfskvec::mix(reinterpret_cast<const float*>(clean.data()), tc.data(), ts.data(), cr, ci, re, im, n);
        }
        lo *= turn[(size_t)n]; lo /= std::abs(lo);
        len += n; nIn += n;
        int m = 0;
        room((size_t)n);
        for (int64_t s = powers * decim; s < nIn; s += decim) idx[(size_t)m++] = place(s);
        gfskvec::firAt(br.data(), bi.data(), taps.data(), L, idx.data(), yr.data(), yi.data(), m);
        for (int j = 0; j < m; j++) pw[j] = yr[(size_t)j] * yr[(size_t)j] + yi[(size_t)j] * yi[(size_t)j];
        powers += m;
        return m;
    }

    // true when output number k can be worked out
    bool ready(int64_t k) const { return (double)k * step + 1 < (double)(nIn - 1); }

    // n output samples from number k on (interpolated between two filter outputs)
    void samples(int64_t k, int n, float* re, float* im) {
        room((size_t)(2 * n));
        const auto split = [&](int j, float& fr) {
            const double t = (double)(k + j) * step;
            const int64_t s = (int64_t)std::floor(t);
            fr = (float)(t - (double)s);
            return s;
        };
        float fr;
        const bool all = step < 2;          // the pairs share most of their filter outputs: each once
        const int64_t s0 = split(0, fr);
        int m = 0;
        if (all) for (const int64_t e = split(n - 1, fr) + 1; s0 + m <= e; m++) { room((size_t)m + 1); idx[(size_t)m] = place(s0 + m); }
        else for (int j = 0; j < n; j++) { const int32_t p = place(split(j, fr)); idx[(size_t)m++] = p; idx[(size_t)m++] = p + 1; }
        gfskvec::firAt(br.data(), bi.data(), taps.data(), L, idx.data(), yr.data(), yi.data(), m);
        for (int j = 0; j < n; j++) {
            const int64_t s = split(j, fr);
            const size_t i = all ? (size_t)(s - s0) : (size_t)(2 * j);
            if (fr < 1e-6f) fr = 0;
            re[j] = yr[i] * (1 - fr) + yr[i + 1] * fr; im[j] = yi[i] * (1 - fr) + yi[i + 1] * fr;
        }
    }

private:
    int32_t place(int64_t s) const { return (int32_t)(s - (L - 1) - first); }   // where the filter for input sample s begins
    void room(size_t n) { if (idx.size() < n) { idx.resize(n); yr.resize(n); yi.resize(n); } }
};

// Watches the average of GfskBlockFront's power over a sliding window, and the noise floor under it: the floor falls with the average at once and
// follows a higher one slowly.
struct GfskPowerWatch {
    static constexpr double kPowerMin = 1e-12;
    std::vector<float> pb;                    // the last `window` power values, then room for the new ones
    int window = 1;                           // power values in the window
    double leak = 0;                          // the floor rises by this part of the difference per power value
    int64_t looked = 0;                       // power values looked at
    double pwSum = 0, floor = 1e30;

    // a window of `outputs` output samples; leakPerOutput: the leak per output sample
    void start(const GfskBlockFront& front, int outputs, double leakPerOutput) {
        const double outs = front.step > 0 ? front.decim / front.step : 1;   // output samples per power value
        window = std::max(1, (int)std::lround(outputs / outs));
        leak = leakPerOutput * outs;
        pb.assign((size_t)(window + GfskBlockFront::kBlock), 0.f);
        looked = 0; pwSum = 0; floor = 1e30;
    }
    float* fresh() { return pb.data() + window; }   // where GfskBlockFront::take() puts the new values

    // n new power values at fresh(). look(q, average) is called for power value q, after the floor followed its average. quiet(lo, hi, top): true
    // when look() would do nothing for averages from lo to hi while the floor rises from `floor` to `top` at most: such a stretch is done in one step.
    template <class Quiet, class Look> void take(int n, Quiet&& quiet, Look&& look) {
        constexpr int kStretch = 128;
        const float* p = fresh();
        for (int at = 0; at < n;) {
            const int m = std::min({n - at, kStretch, window - (int)(looked % window)});
            double sum[kStretch], s = pwSum, lo = 1e300, hi = 0, total = 0;
            for (int j = 0; j < m; j++) {
                s += (double)p[j] - (double)p[j - window];
                sum[j] = s;
                lo = s < lo ? s : lo; hi = s > hi ? s : hi; total += s;
            }
            lo /= window; hi /= window;
            const double top = floor + m * leak * hi;   // the floor stays below this
            if (looked > window && lo > kPowerMin && lo > top && quiet(lo, hi, top)) floor += (total / window - m * floor) * leak;
            else for (int j = 0; j < m; j++) {
                const int64_t q = looked + j;
                if (q <= window) continue;
                const double avg = std::max(sum[j] / window, kPowerMin);
                if (avg < floor) floor = avg;
                else floor += (avg - floor) * leak;
                look(q, avg);
            }
            looked += m; p += m; at += m;
            pwSum = s;
            if (looked % window == 0) { double e = 0; for (int j = 1; j <= window; j++) e += p[-j]; pwSum = e; }   // the running sum drifts: after a burst into digital
                                                                             // silence it went below zero, the floor with it, and every sample then looked like a burst start
        }
        std::memmove(pb.data(), pb.data() + n, (size_t)window * sizeof(float));
    }
};

} // namespace dect2
