// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The front end of the general receiver (general_rx.cpp): from the radio's samples to the channel. The first filter is tuned to the channel and
// decimates in the same step, so that nothing but a check of the samples and that filter runs at the radio's rate; the turn that puts the
// channel on 0 Hz comes behind it. Four values a vector on SSE2 and NEON, eight with AVX2.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/common/ring.h"
#include "dect2/dmr/dmr_dsp.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace dect2 {
namespace genfront {

typedef float Vec4f __attribute__((vector_size(16)));

#define GENF_LOAD(T, p) ({ T v_; std::memcpy(&v_, (p), sizeof v_); v_; })   // no function: one that returns a vector warns about the ABI in g++

// a vector of floats to four sums: every fourth value belongs together
#define GENF_FOLD(o, a) do { float t_[sizeof(a) / sizeof(float)]; std::memcpy(t_, &(a), sizeof t_); \
    for (int j_ = 0; j_ < 4; j_++) (o)[j_] = t_[j_]; \
    for (size_t j_ = 4; j_ < sizeof(a) / sizeof(float); j_++) (o)[j_ & 3] += t_[j_]; } while (0)

constexpr int kPad = 8;   // filters take a whole number of eight taps

// o[m] = the sum of h[k] x[m step + k] over k, m < n, on complex samples; h holds each real tap twice; len and step count floats
template <class V> DECT2_SIMD_BODY void firRealBody(const float* x, size_t step, const float* h, int len, float* o, size_t n) {
    constexpr int L = sizeof(V) / sizeof(float);
    for (size_t m = 0; m < n; m += 4) {
        const size_t left = n - m;   // fewer than four outputs left: the last one again
        const float *p0 = x + m * step, *p1 = left > 1 ? p0 + step : p0, *p2 = left > 2 ? p1 + step : p1, *p3 = left > 3 ? p2 + step : p2;
        V a0 = {}, a1 = {}, a2 = {}, a3 = {}, b0 = {}, b1 = {}, b2 = {}, b3 = {};
        for (int k = 0; k < len; k += 2 * L) {
            const V c = GENF_LOAD(V, h + k), d = GENF_LOAD(V, h + k + L);
            a0 += c * GENF_LOAD(V, p0 + k); b0 += d * GENF_LOAD(V, p0 + k + L);
            a1 += c * GENF_LOAD(V, p1 + k); b1 += d * GENF_LOAD(V, p1 + k + L);
            a2 += c * GENF_LOAD(V, p2 + k); b2 += d * GENF_LOAD(V, p2 + k + L);
            a3 += c * GENF_LOAD(V, p3 + k); b3 += d * GENF_LOAD(V, p3 + k + L);
        }
        a0 += b0; a1 += b1; a2 += b2; a3 += b3;
        float s[4][4];
        GENF_FOLD(s[0], a0); GENF_FOLD(s[1], a1); GENF_FOLD(s[2], a2); GENF_FOLD(s[3], a3);
        for (size_t q = 0; q < std::min<size_t>(left, 4); q++) { o[2 * (m + q)] = s[q][0] + s[q][2]; o[2 * (m + q) + 1] = s[q][1] + s[q][3]; }
    }
}

// the same with complex taps: h their real parts and g their imaginary parts, each twice
template <class V> DECT2_SIMD_BODY void firCplxBody(const float* x, size_t step, const float* h, const float* g, int len, float* o, size_t n) {
    constexpr int L = sizeof(V) / sizeof(float);
    for (size_t m = 0; m < n; m += 2) {
        const size_t left = n - m;
        const float *p0 = x + m * step, *p1 = left > 1 ? p0 + step : p0;
        V a0 = {}, a1 = {}, b0 = {}, b1 = {}, c0 = {}, c1 = {}, d0 = {}, d1 = {};
        for (int k = 0; k < len; k += 2 * L) {
            const V u = GENF_LOAD(V, p0 + k), v = GENF_LOAD(V, p0 + k + L), w = GENF_LOAD(V, p1 + k), z = GENF_LOAD(V, p1 + k + L);
            const V h0 = GENF_LOAD(V, h + k), h1 = GENF_LOAD(V, h + k + L), g0 = GENF_LOAD(V, g + k), g1 = GENF_LOAD(V, g + k + L);
            a0 += h0 * u; b0 += h1 * v; c0 += g0 * u; d0 += g1 * v;
            a1 += h0 * w; b1 += h1 * z; c1 += g0 * w; d1 += g1 * z;
        }
        a0 += b0; a1 += b1; c0 += d0; c1 += d1;
        float s[2][4], t[2][4];
        GENF_FOLD(s[0], a0); GENF_FOLD(s[1], a1); GENF_FOLD(t[0], c0); GENF_FOLD(t[1], c1);
        for (size_t q = 0; q < std::min<size_t>(left, 2); q++) {
            o[2 * (m + q)] = (s[q][0] + s[q][2]) - (t[q][1] + t[q][3]);
            o[2 * (m + q) + 1] = (s[q][1] + s[q][3]) + (t[q][0] + t[q][2]);
        }
    }
}

#ifdef DECT2_X86_DISPATCH
#define GENF_DISPATCH(name, params, args) \
    DECT2_AVX2_TARGET inline void name##Avx2 params { name##Body<Vec8f> args; } \
    inline void name params { if (cpuHasAvx2()) name##Avx2 args; else name##Body<Vec4f> args; }
#else
#define GENF_DISPATCH(name, params, args) inline void name params { name##Body<Vec4f> args; }
#endif
GENF_DISPATCH(firReal, (const float* x, size_t step, const float* h, int len, float* o, size_t n), (x, step, h, len, o, n))
GENF_DISPATCH(firCplx, (const float* x, size_t step, const float* h, const float* g, int len, float* o, size_t n), (x, step, h, g, len, o, n))

// the sum of h[k] x[k] over k < n
inline float dot(const float* h, const float* x, int n) {
    Vec4f a = {}, b = {}, c = {}, d = {};
    int k = 0;
    for (; k + 16 <= n; k += 16) {
        a += GENF_LOAD(Vec4f, h + k) * GENF_LOAD(Vec4f, x + k); b += GENF_LOAD(Vec4f, h + k + 4) * GENF_LOAD(Vec4f, x + k + 4);
        c += GENF_LOAD(Vec4f, h + k + 8) * GENF_LOAD(Vec4f, x + k + 8); d += GENF_LOAD(Vec4f, h + k + 12) * GENF_LOAD(Vec4f, x + k + 12);
    }
    for (; k + 4 <= n; k += 4) a += GENF_LOAD(Vec4f, h + k) * GENF_LOAD(Vec4f, x + k);
    a += b; c += d; a += c;
    float s = (a[0] + a[1]) + (a[2] + a[3]);
    for (; k < n; k++) s += h[k] * x[k];
    return s;
}

// every value a number within +-lim
inline bool inRange(const cf32* x, size_t n, float lim) {
    const float* f = reinterpret_cast<const float*>(x);
    typedef int Vec4i __attribute__((vector_size(16)));
    const Vec4f hi = {lim, lim, lim, lim}, lo = -hi;
    Vec4i ok = {-1, -1, -1, -1};
    size_t i = 0;
    for (; i + 8 <= 2 * n; i += 8) {
        const Vec4f u = GENF_LOAD(Vec4f, f + i), v = GENF_LOAD(Vec4f, f + i + 4);
        ok &= (Vec4i)(u <= hi) & (Vec4i)(u >= lo) & (Vec4i)(v <= hi) & (Vec4i)(v >= lo);
    }
    bool r = (ok[0] & ok[1] & ok[2] & ok[3]) != 0;
    for (; i < 2 * n; i++) r = r && f[i] <= lim && f[i] >= -lim;
    return r;
}

// a FIR filter on complex samples, real or complex taps, one output in D
class Fir {
public:
    // re, im: the taps, the one of the newest sample first; im empty: real taps
    void design(const std::vector<float>& re, const std::vector<float>& im, int d) {
        nt_ = (re.size() + kPad - 1) / kPad * kPad; d_ = (size_t)std::max(1, d);
        setTaps(re, im);
        reset();
    }
    // other taps, as many as before: what came in stays
    void setTaps(const std::vector<float>& re, const std::vector<float>& im) { twice(re, h_); if (im.empty()) g_.clear(); else twice(im, g_); }
    void reset() { hist_.assign(nt_ - 1, cf32(0, 0)); cnt_ = 0; }
    size_t length() const { return nt_; }
    size_t wait() const { return d_ - 1 - cnt_; }   // how many samples come before the one that gives the next output
    // out becomes the outputs
    void process(const cf32* in, size_t n, std::vector<cf32>& out) {
        const size_t base = nt_ - 1, j0 = d_ - cnt_ - 1, nout = j0 < n ? (n - j0 + d_ - 1) / d_ : 0;
        out.resize(nout);
        // the outputs that still need samples of the calls before come from a joint copy, the others from the input itself
        const size_t headIn = std::min(n, base), head = std::min(nout, j0 < base ? (base - j0 + d_ - 1) / d_ : 0);
        x_.resize(base + headIn);
        std::copy(hist_.begin(), hist_.end(), x_.begin());
        std::copy(in, in + headIn, x_.begin() + (std::ptrdiff_t)base);
        if (head) run(x_.data() + j0, out.data(), head);
        if (nout > head) run(in + (j0 + head * d_ - base), out.data() + head, nout - head);
        cnt_ = (cnt_ + n) % d_;
        if (n >= base) std::copy(in + (n - base), in + n, hist_.begin());
        else std::copy(x_.end() - (std::ptrdiff_t)base, x_.end(), hist_.begin());
    }
private:
    void twice(const std::vector<float>& t, std::vector<float>& h) const {
        h.assign(2 * nt_, 0.f);   // the last tap goes with the oldest sample; zeros in front of it
        for (size_t k = 0; k < t.size(); k++) h[2 * (nt_ - 1 - k)] = h[2 * (nt_ - 1 - k) + 1] = t[k];
    }
    void run(const cf32* x, cf32* o, size_t n) const {
        const float* f = reinterpret_cast<const float*>(x);
        if (g_.empty()) firReal(f, 2 * d_, h_.data(), (int)(2 * nt_), reinterpret_cast<float*>(o), n);
        else firCplx(f, 2 * d_, h_.data(), g_.data(), (int)(2 * nt_), reinterpret_cast<float*>(o), n);
    }
    std::vector<float> h_, g_;
    std::vector<cf32> hist_, x_;
    size_t nt_ = 1, d_ = 1, cnt_ = 0;
};

// x[i] *= e^{j (phase + lead + i step)}, the phase carried from call to call; the turn inside a block of 64 comes from a table
class Turn {
public:
    void set(double step) { step_ = step; for (int k = 0; k < kB; k++) { c_[k] = (float)std::cos(step * k); s_[k] = (float)std::sin(step * k); } }
    void reset(double phase) { ph_ = phase; }
    void shift(double by) { ph_ += by; }
    void lead(double by) { lead_ = by; }
    void run(cf32* x, size_t n) {
        float* a = reinterpret_cast<float*>(x);
        for (size_t i = 0; i < n; i += kB, a += 2 * kB) {
            const float c = (float)std::cos(ph_ + lead_), s = (float)std::sin(ph_ + lead_);
            const size_t m = std::min<size_t>(n - i, kB);
            for (size_t k = 0; k < m; k++) {
                const float wr = c_[k] * c - s_[k] * s, wi = c_[k] * s + s_[k] * c, xr = a[2 * k], xi = a[2 * k + 1];
                a[2 * k] = xr * wr - xi * wi;
                a[2 * k + 1] = xr * wi + xi * wr;
            }
            ph_ = std::remainder(ph_ + step_ * (double)m, 2 * math::kPi);
        }
    }
private:
    static constexpr int kB = 64;
    float c_[kB] = {}, s_[kB] = {};
    double step_ = 0, ph_ = 0, lead_ = 0;
};

// The channel at some offset of the input, on 0 Hz and at a rate 2^k below the input's: the same rate and the same passband (+-passHz) as
// qo100::Decimator behind a mixer, in the steps that need the fewest products.
class Tuner {
public:
    void configure(double inRate, double passHz, double minOutRate) {
        in_ = inRate; pass_ = passHz; st_.clear(); lp_.clear();
        int d = 1;
        while (inRate / d / 2 >= minOutRate && inRate / d / 2 > 2.2 * passHz) d *= 2;
        out_ = inRate / d;
        std::vector<int> steps;
        if (d > 1) plan(inRate, d, true, steps);
        double r = inRate;
        for (size_t i = 0; i < steps.size(); i++) {
            const std::vector<float> h = taps(r, steps[i]);
            st_.emplace_back();
            st_.back().design(h, {}, steps[i]);
            if (i == 0) lp_ = h;
            r /= steps[i];
        }
        first_ = steps.empty() ? 1 : steps[0];
        w_ = 0;
        tune(0);
        reset();
    }
    void reset() { for (Fir& f : st_) f.reset(); turn_.reset(-w_ * (double)(first_ - 1)); }
    void tune(double hz) {
        // The phase is that of a mixer in front of the filter, started with the first sample (DSB takes the real part, so it shows there): the turn
        // counts for the sample of the output, and the moved taps are symmetric around the filter's middle, which the lead makes up for.
        const double w = 2 * math::kPi * hz / in_;
        turn_.shift((w_ - w) * (double)(st_.empty() ? 0 : st_[0].wait()));
        turn_.lead(lp_.empty() ? 0 : w * (double)(lp_.size() - 1) / 2);
        w_ = w;
        if (!lp_.empty()) {   // the low-pass moved to the channel
            std::vector<float> re(lp_.size()), im(lp_.size());
            for (size_t k = 0; k < lp_.size(); k++) { const double p = w * ((double)k - (double)(lp_.size() - 1) / 2); re[k] = (float)(lp_[k] * std::cos(p)); im[k] = (float)(lp_[k] * std::sin(p)); }
            st_[0].setTaps(re, im);
        }
        turn_.set(-std::remainder(w * first_, 2 * math::kPi));
    }
    double outRate() const { return out_; }
    // out becomes the channel. Values that are no numbers count as silence, larger ones than +-2 as 2.
    void process(const cf32* x, size_t n, std::vector<cf32>& out) {
        if (!inRange(x, n, 2.f)) {
            clean_.resize(n);
            for (size_t i = 0; i < n; i++) {
                float re = x[i].real(), im = x[i].imag();
                if (!std::isfinite(re) || !std::isfinite(im)) re = im = 0;
                clean_[i] = cf32(std::clamp(re, -2.f, 2.f), std::clamp(im, -2.f, 2.f));
            }
            x = clean_.data();
        }
        if (st_.empty()) { out.assign(x, x + n); turn_.run(out.data(), n); return; }
        for (size_t i = 0; i < st_.size(); i++) {
            std::vector<cf32>& o = i + 1 == st_.size() ? out : i & 1 ? b_ : a_;
            if (i == 0) { st_[0].process(x, n, o); turn_.run(o.data(), o.size()); }
            else { const std::vector<cf32>& p = i & 1 ? a_ : b_; st_[i].process(p.data(), p.size(), o); }
        }
    }
private:
    std::vector<float> taps(double r, int d) const { return dmr::lowpassTaps(pass_, r / d - pass_, r, kStopDb, 9, 1023); }
    // the products of one input sample when a rate r goes down by d in the best steps
    double plan(double r, int d, bool first, std::vector<int>& steps) const {
        double best = 1e300;
        for (int p = d; p >= 2; p /= 2) {
            std::vector<int> rest;
            const double len = std::ceil(((kStopDb - 7.95) / (14.36 * (r / p - 2 * pass_) / r) + 1) / kPad) * kPad;   // as dmr::lowpassTaps has it
            const double c = ((first ? 2 : 1) * len + 12) / p + (p < d ? plan(r / p, d / p, false, rest) / p : 0);   // 12: what an output costs beside its taps
            if (c >= best) continue;
            best = c;
            steps.assign(1, p); steps.insert(steps.end(), rest.begin(), rest.end());
        }
        return best;
    }
    static constexpr double kStopDb = 80;
    double in_ = 1, pass_ = 0, out_ = 1, w_ = 0;
    int first_ = 1;
    std::vector<Fir> st_;
    std::vector<float> lp_;
    Turn turn_;
    std::vector<cf32> clean_, a_, b_;
};

} // namespace genfront
} // namespace dect2
