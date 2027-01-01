// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/fft_any.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/dsp_compat.h"
#include <atomic>
#include <cmath>
#include <cstdint>
#include <utility>

namespace dect2 {
namespace dsp {
namespace {

int log2Of(size_t n) { int l = 0; while (((size_t)1 << l) < n) l++; return l; }

// Decimation in time in double precision. Each pass takes two radix-2 stages at once; the turns of a pass lie side by side, so the loops vectorise.
struct Plan {
    size_t n;
    std::vector<std::pair<uint32_t, uint32_t>> swaps;
    struct Pass { size_t h; std::vector<double> w; };   // six rows of h: the turns by one, two and three steps, real and imaginary
    std::vector<Pass> passes;
    explicit Plan(int lg) : n((size_t)1 << lg) {
        for (size_t i = 1, j = 0; i < n; i++) {
            size_t bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) swaps.push_back({(uint32_t)i, (uint32_t)j});
        }
        for (size_t h = lg & 1 ? 2 : 1; h < n; h *= 4) {
            Pass p{h, std::vector<double>(6 * h)};
            for (size_t k = 0; k < h; k++)
                for (size_t m = 1; m <= 3; m++) {
                    const double a = -2 * math::kPi * (double)(m * k) / (double)(4 * h);
                    p.w[(2 * m - 2) * h + k] = std::cos(a); p.w[(2 * m - 1) * h + k] = std::sin(a);
                }
            passes.push_back(std::move(p));
        }
    }
};

const Plan& planFor(int lg) {
    static std::atomic<const Plan*> all[32];
    const Plan* p = all[lg].load(std::memory_order_acquire);
    if (p) return *p;
    const Plan* fresh = new Plan(lg);
    if (all[lg].compare_exchange_strong(p, fresh)) return *fresh;
    delete fresh;
    return *p;
}

void run(double* __restrict re, double* __restrict im, int lg) {
    const Plan& p = planFor(lg);
    const size_t n = p.n;
    for (const auto& s : p.swaps) { std::swap(re[s.first], re[s.second]); std::swap(im[s.first], im[s.second]); }
    if (lg & 1)
        for (size_t i = 0; i < n; i += 2) {
            const double a = re[i], b = im[i], c = re[i + 1], d = im[i + 1];
            re[i] = a + c; im[i] = b + d; re[i + 1] = a - c; im[i + 1] = b - d;
        }
    for (const Plan::Pass& q : p.passes) {
        const size_t h = q.h;
        const double* __restrict w = q.w.data();
        for (size_t s = 0; s < n; s += 4 * h) {
            double* __restrict r0 = re + s; double* __restrict i0 = im + s;
            double* __restrict r1 = r0 + h; double* __restrict i1 = i0 + h;       // after the bit reversal the second quarter holds the turn by two
            double* __restrict r2 = r0 + 2 * h; double* __restrict i2 = i0 + 2 * h;
            double* __restrict r3 = r0 + 3 * h; double* __restrict i3 = i0 + 3 * h;
            for (size_t k = 0; k < h; k++) {
                const double br = r1[k] * w[2 * h + k] - i1[k] * w[3 * h + k], bi = r1[k] * w[3 * h + k] + i1[k] * w[2 * h + k];
                const double cr = r2[k] * w[k] - i2[k] * w[h + k], ci = r2[k] * w[h + k] + i2[k] * w[k];
                const double dr = r3[k] * w[4 * h + k] - i3[k] * w[5 * h + k], di = r3[k] * w[5 * h + k] + i3[k] * w[4 * h + k];
                const double pr = r0[k] + br, pi = i0[k] + bi, mr = r0[k] - br, mi = i0[k] - bi;
                const double sr = cr + dr, si = ci + di, tr = cr - dr, ti = ci - di;
                r0[k] = pr + sr; i0[k] = pi + si; r2[k] = pr - sr; i2[k] = pi - si;
                r1[k] = mr + ti; i1[k] = mi - tr; r3[k] = mr - ti; i3[k] = mi + tr;
            }
        }
    }
}

template <class T> struct Split {
    std::vector<T> re, im;
    void take(const std::complex<T>* x, size_t n) {
        if (re.size() < n) { re.resize(n); im.resize(n); }
        const T* __restrict v = reinterpret_cast<const T*>(x);
        T* __restrict r = re.data(); T* __restrict i = im.data();
        for (size_t k = 0; k < n; k++) { r[k] = v[2 * k]; i[k] = v[2 * k + 1]; }
    }
    void give(std::complex<T>* x, size_t n) const {
        T* __restrict v = reinterpret_cast<T*>(x);
        const T* __restrict r = re.data(); const T* __restrict i = im.data();
        for (size_t k = 0; k < n; k++) { v[2 * k] = r[k]; v[2 * k + 1] = i[k]; }
    }
};

} // namespace

void fftAny(double* re, double* im, size_t n, bool inverse) {
    if (n < 2) return;
    if (inverse) run(im, re, log2Of(n)); else run(re, im, log2Of(n));   // the inverse: real and imaginary part change places
}

void fftAny(std::vector<std::complex<double>>& a, bool inverse) {
    if (a.size() < 2) return;
    thread_local Split<double> s;
    s.take(a.data(), a.size());
    fftAny(s.re.data(), s.im.data(), a.size(), inverse);
    s.give(a.data(), a.size());
}

void fftAny(std::vector<std::complex<float>>& a, bool inverse) {
    if (a.size() < 2) return;
    thread_local Split<float> s;
    s.take(a.data(), a.size());
    fftSplit(s.re.data(), s.im.data(), log2Of(a.size()), inverse);
    s.give(a.data(), a.size());
}

} // namespace dsp
} // namespace dect2
