// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Several 802.15.4 channels of one capture, each mixed to 0 and resampled to the receiver's rate like ChannelFilter does it, with one filter for all
// of them. The channels lie 5 MHz apart, so their mixers differ only by a factor that repeats after a few samples (4 at 20 Msps): the filter's
// products are summed once for each place in that period, which are the lanes of the vectors, and a channel is a short sum of those with its own
// factors.
#pragma once
#include "../zigbee/oqpsk_search.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/ring.h"
#include "dect2/common/window.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace dect2 {
namespace whart {

constexpr int kLanes = 8;   // the filter's sums: one for each place of an input sample modulo 8

// n complex samples copied, turned by tc + j ts times the phase (pr, pi) when those are there (every value twice); returns the sum of their
// squares, not finite when a sample is not
template <class K>
DECT2_SIMD_BODY float takeBody(const float* x, const float* tc, const float* ts, float pr, float pi, float* o, size_t n) {
    using V = typename K::V;
    constexpr size_t N = sizeof(V) / sizeof(float);
    float sg[N], pw[N], total = 0;
    for (size_t k = 0; k < N; k++) sg[k] = k & 1 ? 1.f : -1.f;
    const V sign = OQPSK_LOAD(sg);
    V p = {}, p1 = {};
    size_t i = 0;
    if (!tc) for (; i + 2 * N <= 2 * n; i += 2 * N) {   // two sums: neither waits for the other
        const V v = OQPSK_LOAD(x + i), w = OQPSK_LOAD(x + i + N);
        p += v * v; p1 += w * w;
        OQPSK_STORE(o + i, v); OQPSK_STORE(o + i + N, w);
    }
    p += p1;
    for (; i + N <= 2 * n; i += N) {
        V v = OQPSK_LOAD(x + i);
        p += v * v;
        if (tc) {
            const V c = OQPSK_LOAD(tc + i), s = OQPSK_LOAD(ts + i);
            V w;
            K::swap(w, v);
            v = v * (c * pr - s * pi) + w * ((c * pi + s * pr) * sign);
        }
        OQPSK_STORE(o + i, v);
    }
    OQPSK_STORE(pw, p);
    for (size_t k = 0; k < N; k++) total += pw[k];
    for (; i < 2 * n; i += 2) {
        const float a = x[i], b = x[i + 1], c = tc ? tc[i] * pr - ts[i] * pi : 1.f, s = tc ? tc[i] * pi + ts[i] * pr : 0.f;
        total += a * a + b * b;
        o[i] = a * c - b * s; o[i + 1] = a * s + b * c;
    }
    return total;
}
OQPSK_DISPATCH(float, take, (const float* x, const float* tc, const float* ts, float pr, float pi, float* o, size_t n), (x, tc, ts, pr, pi, o, n))

// The filter's sums for m outputs: s[2 kLanes k + 2 l] + j s[.. + 1] for the input samples at places l modulo kLanes. h: the taps, each twice,
// 2 kLanes nb values; output k starts at input sample k D. Two outputs at a time share the taps' loads.
template <class K>
DECT2_SIMD_BODY void sumLanesBody(const float* x, const float* h, int nb, int D, float* s, size_t m) {
    using V = typename K::V;
    constexpr int N = sizeof(V) / sizeof(float);
    static_assert(kLanes == 8 && N <= kLanes, "the lanes are whole pairs of vectors");
    const size_t next = 2 * (size_t)D;
    const auto one = [&](size_t k, int l) __attribute__((always_inline)) {   // lanes l .. l + 2 N of outputs k and k + 1
        const float *p = x + next * k + l, *c = h + l;
        V a0 = {}, a1 = {}, b0 = {}, b1 = {};
        for (int b = 0; b < nb; b++, p += 2 * kLanes, c += 2 * kLanes) {
            const V c0 = OQPSK_LOAD(c), c1 = OQPSK_LOAD(c + N);
            a0 += OQPSK_LOAD(p) * c0; a1 += OQPSK_LOAD(p + N) * c1;
            b0 += OQPSK_LOAD(p + next) * c0; b1 += OQPSK_LOAD(p + next + N) * c1;
        }
        float* o = s + 2 * kLanes * k + l;
        OQPSK_STORE(o, a0); OQPSK_STORE(o + N, a1); OQPSK_STORE(o + 2 * kLanes, b0); OQPSK_STORE(o + 2 * kLanes + N, b1);
    };
    for (size_t k = 0; k < m; k += 2) for (int l = 0; l < 2 * kLanes; l += 2 * N) one(k, l);
}
OQPSK_DISPATCH(void, sumLanes, (const float* x, const float* h, int nb, int D, float* s, size_t m), (x, h, nb, D, s, m))

// One channel of the sums, o[k] for k < m. f: its factors, for each of the P numbers of an output modulo P (the first one has number k0) 2 P values
// for the real part and 2 P for the imaginary part.
template <int P>
DECT2_SIMD_BODY void combine(const float* s, const float* f, size_t k0, float* o, size_t m) {
    using oqpsk::Vec4f;
    for (size_t k = 0; k < m; k++, s += 2 * kLanes) {
        const float* w = f + (size_t)(4 * P) * ((k0 + k) & (size_t)(P - 1));
        Vec4f re = {}, im = {}, v, g;
        for (int i = 0; i < 2 * P; i += 4) { std::memcpy(&v, s + i, sizeof v); std::memcpy(&g, w + i, sizeof g); re += v * g; std::memcpy(&g, w + 2 * P + i, sizeof g); im += v * g; }
        const Vec4f u = __builtin_shufflevector(re, im, 0, 4, 1, 5) + __builtin_shufflevector(re, im, 2, 6, 3, 7);
        const Vec4f y = u + __builtin_shufflevector(u, u, 2, 3, 0, 1);
        std::memcpy(o + 2 * k, &y, 2 * sizeof(float));
    }
}

class ChannelBank {
public:
    static constexpr size_t kBlock = 1024;   // input samples at a time

    // offsets: the channels' centres from the capture's, whole multiples of 5 MHz apart. False where the bank does not fit the rates: the output rate
    // must divide the input rate and 5 MHz must repeat after 4 or 8 samples (20 and 40 Msps do, 30.72 does not).
    bool configure(double inRate, double outRate, const std::vector<double>& offsets) {
        nc_ = 0;
        const double d = inRate / outRate;
        D_ = (int)std::lround(d);
        if (offsets.empty() || D_ < 2 || std::fabs(d - D_) > 1e-9) return false;
        const auto repeats = [&](int p) { return std::fabs(std::remainder(5e6 / inRate * p, 1.0)) < 1e-9; };
        P_ = repeats(kLanes / 2) ? kLanes / 2 : kLanes;
        if (!repeats(P_)) return false;
        // the prototype of ExactResampler with 8 lobes at phase 0 (exact_resampler.cpp): output k lies on input sample k D
        const int half = 8 * D_;
        const double fc = 0.5 / D_ * 0.97, i0 = window::besselI0(8.0);
        nT_ = 2 * half - 1;
        std::vector<double> t((size_t)nT_);
        double sum = 0;
        for (int k = 0; k < nT_; k++) {
            const double x = k - (half - 1), u = 2 * math::kPi * fc * x;
            t[(size_t)k] = (x == 0 ? 1.0 : std::sin(u) / u) * window::besselI0(8.0 * std::sqrt(1.0 - x / half * (x / half))) / i0;
            sum += t[(size_t)k];
        }
        nT_ = (nT_ + kLanes - 1) / kLanes * kLanes;   // zeros behind
        taps_.assign(2 * (size_t)nT_, 0.f);
        for (size_t k = 0; k < t.size(); k++) taps_[2 * k] = taps_[2 * k + 1] = (float)(t[k] / sum);
        // what is left of the offsets beside whole multiples of 5 MHz is mixed out in front (nothing with the capture on a channel's centre)
        const double rest = std::remainder(offsets[0], 5e6);
        first_ = std::fabs(rest) < 1e-3 ? 0 : rest / inRate;
        // the channels' own mixers, from the place of an input sample modulo P and the number of the output modulo P
        fac_.clear();
        for (double o : offsets) {
            const double ch = std::round((o - rest) / 5e6);
            for (int k = 0; k < P_; k++) {
                std::vector<float> im;
                for (int p = 0; p < P_; p++) {
                    const double a = -2 * math::kPi * std::remainder(5e6 / inRate * ch * (k * D_ - (half - 1) + p), 1.0);
                    fac_.push_back((float)std::cos(a)); fac_.push_back((float)-std::sin(a));
                    im.push_back((float)std::sin(a)); im.push_back((float)std::cos(a));
                }
                fac_.insert(fac_.end(), im.begin(), im.end());
            }
        }
        nc_ = offsets.size();
        had_ = (size_t)(half - 1);
        in_.assign((size_t)(nT_ + D_) + kBlock + (size_t)D_, cf32(0, 0));   // the last D: the second of a pair of outputs may lie behind the last one
        outs_ = 0; turn_ = 0;
        cos_.clear(); sin_.clear();
        if (first_ != 0)
            for (size_t k = 0; k < 2 * kBlock; k++) {
                const double a = -2 * math::kPi * std::remainder(first_ * (double)(k / 2), 1.0);
                cos_.push_back((float)std::cos(a)); sin_.push_back((float)std::sin(a));
            }
        return true;
    }
    bool on() const { return nc_ > 0; }

    // at most kBlock samples; out[c] gets the new samples of channel c appended. Returns the sum of the samples' squares.
    float process(const cf32* x, size_t n, std::vector<std::vector<cf32>>& out) {
        const auto takeAll = [&](const cf32* v) {
            return take(reinterpret_cast<const float*>(v), cos_.empty() ? nullptr : cos_.data(), sin_.data(), (float)std::cos(2 * math::kPi * turn_),
                        (float)std::sin(2 * math::kPi * turn_), reinterpret_cast<float*>(&in_[had_]), n);
        };
        float pw = takeAll(x);
        if (!std::isfinite(pw)) {   // samples that are not numbers count as silence
            cf32 c[kBlock];
            for (size_t i = 0; i < n; i++) c[i] = std::isfinite(std::norm(x[i])) ? x[i] : cf32(0, 0);
            pw = takeAll(c);
        }
        turn_ = std::remainder(turn_ - std::remainder(first_ * (double)n, 1.0), 1.0);
        had_ += n;
        if (had_ < (size_t)nT_) return pw;
        const size_t m = (had_ - (size_t)nT_) / (size_t)D_ + 1;
        sums_.resize(2 * (size_t)kLanes * (m + 1));
        const size_t used = m * (size_t)D_;
        sumLanes(reinterpret_cast<const float*>(in_.data()), taps_.data(), nT_ / kLanes, D_, sums_.data(), m);
        if (P_ == kLanes / 2)   // the places repeat after half the lanes
            for (size_t k = 0; k < m; k++) { float* q = &sums_[2 * kLanes * k]; for (int l = 0; l < kLanes; l++) q[l] += q[kLanes + l]; }
        for (size_t c = 0; c < nc_; c++) {
            const size_t from = out[c].size();
            out[c].resize(from + m);
            const float* f = &fac_[c * (size_t)(4 * P_ * P_)];
            float* o = reinterpret_cast<float*>(&out[c][from]);
            if (P_ == kLanes / 2) combine<kLanes / 2>(sums_.data(), f, outs_, o, m); else combine<kLanes>(sums_.data(), f, outs_, o, m);
        }
        std::copy(in_.begin() + (ptrdiff_t)used, in_.begin() + (ptrdiff_t)had_, in_.begin());
        had_ -= used;
        outs_ = (outs_ + m) % (size_t)P_;
        return pw;
    }

private:
    int D_ = 0, P_ = 0, nT_ = 0;
    size_t nc_ = 0, outs_ = 0;                // outs_: the number of the next output modulo P
    double first_ = 0, turn_ = 0;
    std::vector<float> taps_, fac_, cos_, sin_, sums_;
    size_t had_ = 0;
    std::vector<cf32> in_;                    // the input that the filter still needs: had_ samples
};

} // namespace whart
} // namespace dect2
