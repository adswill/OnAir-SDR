// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Correlation power by FFT (see gnss_corr.h). With f = n2 a + b and i = k + n1 m:
//   y[k + n1 m] = sum_b exp(j 2 pi b m / n2) exp(j 2 pi b k / N) sum_a Y[n2 a + b] exp(j 2 pi a k / n1)
// The inner sums run for eight b at a time (neighbours in memory), the outer ones for eight k at a time, whose outputs are neighbours in memory
// again: no reordering pass, and each short transform (16 to 256 points of eight lanes) stays in the first level cache.
#include "dect2/gnss/gnss_corr.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace dect2 {

namespace {
constexpr int kMaxShort = 256;

#if defined(__clang__)
#define GNSS_SHUF(a, b, ...) __builtin_shufflevector(a, b, __VA_ARGS__)
#else
typedef int Vec8i __attribute__((vector_size(32)));
#define GNSS_SHUF(a, b, ...) __builtin_shuffle(a, b, Vec8i{__VA_ARGS__})
#endif

// eight rows of eight: v[r][c] becomes v[c][r]
DECT2_SIMD_BODY void transpose8(Vec8f* v) {
    Vec8f a[8], b[8];
    for (int i = 0; i < 4; i++) {
        a[2 * i] = GNSS_SHUF(v[2 * i], v[2 * i + 1], 0, 8, 2, 10, 4, 12, 6, 14);
        a[2 * i + 1] = GNSS_SHUF(v[2 * i], v[2 * i + 1], 1, 9, 3, 11, 5, 13, 7, 15);
    }
    for (int h = 0; h < 8; h += 4) for (int i = 0; i < 2; i++) {
        b[h + i] = GNSS_SHUF(a[h + i], a[h + i + 2], 0, 1, 8, 9, 4, 5, 12, 13);
        b[h + i + 2] = GNSS_SHUF(a[h + i], a[h + i + 2], 2, 3, 10, 11, 6, 7, 14, 15);
    }
    for (int i = 0; i < 4; i++) {
        v[i] = GNSS_SHUF(b[i], b[i + 4], 0, 1, 2, 3, 8, 9, 10, 11);
        v[i + 4] = GNSS_SHUF(b[i], b[i + 4], 4, 5, 6, 7, 12, 13, 14, 15);
    }
}

// Inverse transform of n points (a power of two up to kMaxShort) of eight lanes, natural order in and out (Stockham, radix 4, a last radix 2 pass
// for the odd powers). x and y are scratch of 2 n vectors (re, im); returns the one that holds the result.
DECT2_SIMD_BODY Vec8f* shortInverse(Vec8f* x, Vec8f* y, int n, const float* tw) {
    int l = n, s = 1;                                           // l: length still to transform, s: transforms done side by side
    for (; l >= 4; l >>= 2, s <<= 2) {
        const int q = l / 4;
        for (int p = 0; p < q; p++, tw += 6) {
            const float w1r = tw[0], w1i = tw[1], w2r = tw[2], w2i = tw[3], w3r = tw[4], w3i = tw[5];
            for (int i = 0; i < s; i++) {
                const Vec8f* a = x + 2 * (s * p + i);
                Vec8f* o = y + 2 * (4 * s * p + i);
                const Vec8f ar = a[0], ai = a[1], br = a[2 * s * q], bi = a[2 * s * q + 1];
                const Vec8f cr = a[4 * s * q], ci = a[4 * s * q + 1], dr = a[6 * s * q], di = a[6 * s * q + 1];
                const Vec8f e0r = ar + cr, e0i = ai + ci, e1r = ar - cr, e1i = ai - ci;
                const Vec8f e2r = br + dr, e2i = bi + di, e3r = di - bi, e3i = br - dr;     // e3 = +j (b - d)
                o[0] = e0r + e2r; o[1] = e0i + e2i;
                const Vec8f t1r = e1r + e3r, t1i = e1i + e3i, t2r = e0r - e2r, t2i = e0i - e2i, t3r = e1r - e3r, t3i = e1i - e3i;
                if (p == 0) {
                    o[2 * s] = t1r; o[2 * s + 1] = t1i; o[4 * s] = t2r; o[4 * s + 1] = t2i; o[6 * s] = t3r; o[6 * s + 1] = t3i;
                } else {
                    o[2 * s] = t1r * w1r - t1i * w1i; o[2 * s + 1] = t1r * w1i + t1i * w1r;
                    o[4 * s] = t2r * w2r - t2i * w2i; o[4 * s + 1] = t2r * w2i + t2i * w2r;
                    o[6 * s] = t3r * w3r - t3i * w3i; o[6 * s + 1] = t3r * w3i + t3i * w3r;
                }
            }
        }
        std::swap(x, y);
    }
    if (l == 2) {
        for (int i = 0; i < s; i++) {
            const Vec8f ar = x[2 * i], ai = x[2 * i + 1], br = x[2 * (s + i)], bi = x[2 * (s + i) + 1];
            y[2 * i] = ar + br; y[2 * i + 1] = ai + bi;
            y[2 * (s + i)] = ar - br; y[2 * (s + i) + 1] = ai - bi;
        }
        std::swap(x, y);
    }
    return x;
}

struct Job {
    int n1, n2;
    const float* const* xr; const float* const* xi;
    const float *cr, *ci, *tw1, *tw2, *twStart, *twStep;
    Vec8f* mid;
    float* P;
};

DECT2_SIMD_BODY void gnssCorrPowerBody(const Job& j) {
    Vec8f bufA[2 * kMaxShort], bufB[2 * kMaxShort];
    const int n1 = j.n1, n2 = j.n2;
    for (int b = 0; b < n2; b += 8) {
        for (int a = 0; a < n1; a++) {
            Vec8f xr, xi, cr, ci;
            DECT2_VEC_LOAD(xr, j.xr[a] + b); DECT2_VEC_LOAD(xi, j.xi[a] + b);
            DECT2_VEC_LOAD(cr, j.cr + a * n2 + b); DECT2_VEC_LOAD(ci, j.ci + a * n2 + b);
            bufA[2 * a] = xr * cr + xi * ci;
            bufA[2 * a + 1] = xi * cr - xr * ci;
        }
        const Vec8f* r = shortInverse(bufA, bufB, n1, j.tw1);
        const float* st = j.twStart + 2 * (size_t)n1 * (size_t)(b / 8);
        for (int k = 0; k < n1; k += 8) {
            Vec8f re[8], im[8];
            for (int l = 0; l < 8; l++) {
                // exp(j 2 pi (b + c) k / N) for the lanes c = 0 .. 7: the value at b times the one at c
                Vec8f sr, si;
                DECT2_VEC_LOAD(sr, j.twStep + 16 * (k + l)); DECT2_VEC_LOAD(si, j.twStep + 16 * (k + l) + 8);
                const float br = st[2 * (k + l)], bi = st[2 * (k + l) + 1];
                const Vec8f wr = sr * br - si * bi, wi = sr * bi + si * br;
                const Vec8f vr = r[2 * (k + l)], vi = r[2 * (k + l) + 1];
                re[l] = vr * wr - vi * wi;
                im[l] = vr * wi + vi * wr;
            }
            transpose8(re);
            transpose8(im);
            Vec8f* m = j.mid + (size_t)(k / 8) * 2 * (size_t)n2 + 2 * (size_t)b;
            for (int c = 0; c < 8; c++) { m[2 * c] = re[c]; m[2 * c + 1] = im[c]; }
        }
    }
    for (int k = 0; k < n1; k += 8) {
        // transformed where it lies: this block of mid is not read again
        const Vec8f* r = shortInverse(j.mid + (size_t)(k / 8) * 2 * (size_t)n2, bufB, n2, j.tw2);
        for (int i = 0; i < n2; i++) {
            float* p = j.P + (size_t)i * (size_t)n1 + k;
            Vec8f v;
            DECT2_VEC_LOAD(v, p);
            v += r[2 * i] * r[2 * i] + r[2 * i + 1] * r[2 * i + 1];
            DECT2_VEC_STORE(p, v);
        }
    }
}
DECT2_AVX2_DISPATCH(void, gnssCorrPower, (const Job& j), (j))

// The largest of P (the first one, when several are equal) and the sum
DECT2_SIMD_BODY void peakAndSumBody(const float* P, int N, float& bv, int& bn, double& sum) {
    Vec8f hi = {};
    sum = 0;
    for (int n = 0; n < N;) {
        Vec8f s = {}, v;
        for (const int e = std::min(N, n + 512); n < e; n += 8) { DECT2_VEC_LOAD(v, P + n); hi = v > hi ? v : hi; s += v; }   // N is a multiple of eight
        float l[8];
        DECT2_VEC_STORE(l, s);
        for (float x : l) sum += x;
    }
    float l[8];
    DECT2_VEC_STORE(l, hi);
    bv = *std::max_element(l, l + 8); bn = 0;
    if (bv > 0) while (bn < N - 1 && P[bn] != bv) bn++;
}
DECT2_AVX2_DISPATCH(void, peakAndSum, (const float* P, int N, float& bv, int& bn, double& sum), (P, N, bv, bn, sum))

std::vector<float> shortTwiddles(int n) {
    std::vector<float> t;
    for (int l = n; l >= 4; l >>= 2)
        for (int p = 0; p < l / 4; p++)
            for (int h = 1; h <= 3; h++) { const double a = 2 * M_PI * h * p / l; t.push_back((float)std::cos(a)); t.push_back((float)std::sin(a)); }
    return t;
}
} // namespace

void GnssCorrelator::init(int log2n) {
    if (n_ == 1 << log2n) return;
    n_ = 1 << log2n;
    n1_ = 1 << (log2n / 2); n2_ = n_ / n1_;
    tw1_ = shortTwiddles(n1_); tw2_ = shortTwiddles(n2_);
    twStart_.resize(2 * (size_t)n1_ * (size_t)(n2_ / 8));
    twStep_.resize(16 * (size_t)n1_);
    for (int k = 0; k < n1_; k++) {
        for (int g = 0; g < n2_ / 8; g++) {
            const double a = 2 * M_PI * 8 * g * k / n_;
            twStart_[2 * ((size_t)g * (size_t)n1_ + (size_t)k)] = (float)std::cos(a);
            twStart_[2 * ((size_t)g * (size_t)n1_ + (size_t)k) + 1] = (float)std::sin(a);
        }
        for (int c = 0; c < 8; c++) {
            const double a = 2 * M_PI * c * k / n_;
            twStep_[16 * (size_t)k + (size_t)c] = (float)std::cos(a);
            twStep_[16 * (size_t)k + 8 + (size_t)c] = (float)std::sin(a);
        }
    }
    mid_.assign(2 * (size_t)n_ + 8, 0.f);      // 8 more: it starts on a vector boundary
    wrapRe_.assign((size_t)n2_, 0.f); wrapIm_.assign((size_t)n2_, 0.f);
    rowRe_.assign((size_t)n1_, nullptr); rowIm_.assign((size_t)n1_, nullptr);
}

void gnssPeakAndSum(const float* P, int N, float& bv, int& bn, double& sum) { peakAndSum(P, N, bv, bn, sum); }

void GnssCorrelator::addPower(const float* xRe, const float* xIm, const float* cRe, const float* cIm, int q, float* P) {
    for (int a = 0; a < n1_; a++) {
        const int at = (((a * n2_ + q) % n_) + n_) % n_;
        rowRe_[(size_t)a] = xRe + at; rowIm_[(size_t)a] = xIm + at;
        if (at + n2_ <= n_) continue;
        for (int b = 0; b < n2_; b++) { wrapRe_[(size_t)b] = xRe[(at + b) % n_]; wrapIm_[(size_t)b] = xIm[(at + b) % n_]; }
        rowRe_[(size_t)a] = wrapRe_.data(); rowIm_[(size_t)a] = wrapIm_.data();
    }
    gnssCorrPower({n1_, n2_, rowRe_.data(), rowIm_.data(), cRe, cIm, tw1_.data(), tw2_.data(), twStart_.data(), twStep_.data(), reinterpret_cast<Vec8f*>((reinterpret_cast<uintptr_t>(mid_.data()) + 31) & ~(uintptr_t)31), P});
}

} // namespace dect2
