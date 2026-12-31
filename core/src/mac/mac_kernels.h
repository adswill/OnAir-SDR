// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The vector loops of the MAC receiver (mac_rx.cpp): the FM discriminator, the de-emphasis, the line sync search, the interpolator, the picture.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include "dect2/mac/mac_proto.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace dect2 {
namespace macvec {

typedef int32_t Vec8i __attribute__((vector_size(32)));
typedef float Vec4f __attribute__((vector_size(16)));
typedef double Vec4d __attribute__((vector_size(32)));
typedef int32_t Vec4i __attribute__((vector_size(16)));

constexpr int kTaps = 16, kPhases = 256;   // the polyphase interpolator

inline float laneSum(const Vec8f& v) { float a[8]; std::memcpy(a, &v, sizeof a); return ((a[0] + a[4]) + (a[1] + a[5])) + ((a[2] + a[6]) + (a[3] + a[7])); }

// All ones where a < b, by the sign of the difference: GCC takes a comparison of eight floats apart into single ones without AVX. Macros, because a
// function that returns eight floats has another calling convention with AVX than without.
#define DECT2_MAC_LESS(a, b) ((Vec8i)((a) - (b)) >> 31)
#define DECT2_MAC_PICK(m, a, b) ((Vec8f)(((Vec8i)(a) & (m)) | ((Vec8i)(b) & ~(m))))
#define DECT2_MAC_ABS(a) ((Vec8f)((Vec8i)(a) & 0x7fffffff))

// The discriminator: d[i] = the angle of x[i] conj(x[i-1]) for i < n, by the polynomial of atvdsp::fastAtan2, and the sum of |x|^2 added to `power`.
// Samples that are not finite count as zero. (pr, pi) is the sample before x[0] and becomes the last one. `d` needs room for n rounded up to a
// multiple of 8.
DECT2_SIMD_BODY void discriminateBody(const cf32* x, size_t n, float& pr, float& pi, float* d, double& power) {
    constexpr size_t kBlk = 512;
    float re[kBlk + 8], im[kBlk + 8];   // [0]: the sample before
    const Vec8f zero = {}, halfPi = zero + 1.57079632679f, onePi = zero + 3.14159265359f, tiny = zero + 1e-37f;
    for (size_t at = 0; at < n; at += kBlk) {
        const size_t m = std::min(kBlk, n - at), up = (m + 7) & ~(size_t)7;
        const float* xf = reinterpret_cast<const float*>(x + at);
        re[0] = pr; im[0] = pi;
        for (size_t i = 0; i < m; i++) { re[i + 1] = xf[2 * i]; im[i + 1] = xf[2 * i + 1]; }
        for (size_t i = m; i < up; i++) re[i + 1] = im[i + 1] = 0.f;
        Vec8f sum = zero;
        for (size_t i = 1; i <= up; i += 8) {   // a finite q minus itself is zero, any other is not a number
            Vec8f r, q; DECT2_VEC_LOAD(r, re + i); DECT2_VEC_LOAD(q, im + i);
            const Vec8f e = r * r + q * q;
            const Vec8i bad = ((Vec8i)(Vec8f)(e - e) << 1) >> 31;
            r = (Vec8f)((Vec8i)r & ~bad); q = (Vec8f)((Vec8i)q & ~bad);
            DECT2_VEC_STORE(re + i, r); DECT2_VEC_STORE(im + i, q);
            sum += (Vec8f)((Vec8i)e & ~bad);
        }
        power += laneSum(sum);
        pr = re[m]; pi = im[m];
        for (size_t i = 0; i < up; i += 8) {
            Vec8f ar, ai, br, bi;
            DECT2_VEC_LOAD(ar, re + i); DECT2_VEC_LOAD(ai, im + i); DECT2_VEC_LOAD(br, re + i + 1); DECT2_VEC_LOAD(bi, im + i + 1);
            const Vec8f yy = bi * ar - br * ai, xx = br * ar + bi * ai + zero, ax = DECT2_MAC_ABS(xx), ay = DECT2_MAC_ABS(yy);
            const Vec8i steep = DECT2_MAC_LESS(ax, ay);
            const Vec8f hi = DECT2_MAC_PICK(steep, ay, ax), lo = DECT2_MAC_PICK(steep, ax, ay);
            const Vec8f a = lo / (hi + tiny), q = a * a;   // 0 at a zero sample (+ zero above: no minus zero there)
            Vec8f r = a + a * q * (-0.327622764f + q * (0.15931422f - 0.0464964749f * q));
            r = DECT2_MAC_PICK(steep, halfPi - r, r);
            r = DECT2_MAC_PICK((Vec8i)xx >> 31, onePi - r, r);
            r = (Vec8f)((Vec8i)r ^ ((Vec8i)yy & INT32_MIN));
            DECT2_VEC_STORE(d + at + i, r);
        }
    }
}
DECT2_AVX2_DISPATCH(inline void, discriminate, (const cf32* x, size_t n, float& pr, float& pi, float* d, double& power), (x, n, pr, pi, d, power))

// From phase steps to volts: a carrier offset is taken out of the phase step itself (the same as mixing before the discriminator), then the
// de-emphasis y[n] = b0 x[n] + b1 x[n-1] - a1 y[n-1], written over eight samples: y[n] = the sum of c[k] x[n-k] over k <= 8, + (-a1)^8 y[n-8].
struct Deemphasis {
    static constexpr int kHist = 8, kBlk = 1024;
    float b0 = 1, b1 = 0, p = 0, c[9] = {}, p8 = 0;
    float xh[kHist] = {}, yh[kHist] = {};   // the last eight inputs and outputs
    void set(const mac::Iir1& f) {
        b0 = f.b0; b1 = f.b1; p = -f.a1;
        double pk = 1;
        for (int k = 0; k <= 8; k++) { c[k] = (float)((k < 8 ? b0 * pk : 0.0) + (k > 0 ? b1 * pk / p : 0.0)); pk *= p; }
        p8 = (float)(pk / p);
        for (int i = 0; i < kHist; i++) xh[i] = yh[i] = 0.f;
    }
};
DECT2_SIMD_BODY void phaseToVoltsBody(Deemphasis& s, float* d, size_t n, float turn, float scale) {
    constexpr int H = Deemphasis::kHist, B = Deemphasis::kBlk;
    float x[H + B], y[H + B];
    std::memcpy(x, s.xh, sizeof s.xh); std::memcpy(y, s.yh, sizeof s.yh);
    const Vec8f zero = {}, pi = zero + 3.14159265359f, twoPi = zero + 6.28318530718f, p8 = zero + s.p8;
    Vec8f c[9];
    for (int k = 0; k <= 8; k++) c[k] = zero + s.c[k];
    for (size_t at = 0; at < n; at += (size_t)B) {
        const int m = (int)std::min((size_t)B, n - at);
        float* o = d + at;
        int i = 0;
        for (; i + 8 <= m; i += 8) {
            Vec8f v; DECT2_VEC_LOAD(v, o + i);
            v -= turn;
            v -= (Vec8f)((Vec8i)twoPi & DECT2_MAC_LESS(pi, v));
            v += (Vec8f)((Vec8i)twoPi & DECT2_MAC_LESS(v, -pi));
            v *= scale;
            DECT2_VEC_STORE(x + H + i, v);
        }
        for (; i < m; i++) { float v = o[i] - turn; if (v > 3.14159265359f) v -= 6.28318530718f; if (v < -3.14159265359f) v += 6.28318530718f; x[H + i] = v * scale; }
        i = 0;
        Vec8f last; DECT2_VEC_LOAD(last, y);
        for (; i + 8 <= m; i += 8) {
            Vec8f a = zero, v;
            for (int k = 0; k <= 8; k++) { DECT2_VEC_LOAD(v, x + H + i - k); a += v * c[k]; }
            a += last * p8;   // last: the only sum that waits for the group before
            last = a;
            DECT2_VEC_STORE(y + H + i, a);
            a += 0.5f;
            DECT2_VEC_STORE(o + i, a);
        }
        for (; i < m; i++) { y[H + i] = s.b0 * x[H + i] + s.b1 * x[H + i - 1] + s.p * y[H + i - 1]; o[i] = y[H + i] + 0.5f; }
        std::memmove(x, x + m, sizeof s.xh); std::memmove(y, y + m, sizeof s.yh);
        for (int k = 0; k < H; k++) if (std::fabs(y[k]) < 1e-20f) y[k] = 0.f;   // silence: no denormal numbers
    }
    std::memcpy(s.xh, x, sizeof s.xh); std::memcpy(s.yh, y, sizeof s.yh);
}
DECT2_AVX2_DISPATCH(inline void, phaseToVolts, (Deemphasis& s, float* d, size_t n, float turn, float scale), (s, d, n, turn, scale))

// ---- the line sync search. Lines are added up first, the odd ones negated (the sync word is inverted from line to line), and the word is looked
// for in the sum: the same numbers as a correlation of every line added up afterwards.
constexpr int kFoldMax = mac::kLineSamples + 64;

// f[s] += sign * |b[(int)(x0 + s step)] - 0.5| for s < n <= kFoldMax
DECT2_SIMD_BODY void foldLineBody(const float* b, double x0, double step, float sign, float* f, int n) {
    int32_t idx[kFoldMax + 8];
    float v[kFoldMax + 8];
    for (int s = 0; s < n; s++) idx[s] = (int32_t)((double)s * step + x0);
    for (int s = 0; s < n; s++) v[s] = b[idx[s]];
    const Vec8i absMask = Vec8i{} + 0x7fffffff;
    int s = 0;
    for (; s + 8 <= n; s += 8) {
        Vec8f a, w;
        DECT2_VEC_LOAD(a, v + s); DECT2_VEC_LOAD(w, f + s);
        w += (Vec8f)((Vec8i)(a - 0.5f) & absMask) * sign;
        DECT2_VEC_STORE(f + s, w);
    }
    for (; s < n; s++) f[s] += sign * std::fabs(v[s] - 0.5f);
}
DECT2_AVX2_DISPATCH(inline void, foldLine, (const float* b, double x0, double step, float sign, float* f, int n), (b, x0, step, sign, f, n))

// o[k] = |the sum of +-f[k + at[j]] over the six bits of the word| for k < n
DECT2_SIMD_BODY void matchWordBody(const float* f, const int* at, const float* word, float* o, int n) {
    for (int k = 0; k < n; k++)
        o[k] = std::fabs(word[0] * f[k + at[0]] + word[1] * f[k + at[1]] + word[2] * f[k + at[2]] + word[3] * f[k + at[3]] + word[4] * f[k + at[4]] + word[5] * f[k + at[5]]);
}
DECT2_AVX2_DISPATCH(inline void, matchWord, (const float* f, const int* at, const float* word, float* o, int n), (f, at, word, o, n))

// o[k] = a[k] + the greatest of b[k - 3 .. k + 3] for k < n; b is a line of n values that goes on at its start. Gives the sum of o.
DECT2_SIMD_BODY double joinHalvesBody(const float* a, const float* b, float* o, int n) {
    float w[kFoldMax + 8];
    std::memcpy(w, b + n - 3, 3 * sizeof(float)); std::memcpy(w + 3, b, (size_t)n * sizeof(float)); std::memcpy(w + 3 + n, b, 3 * sizeof(float));
    for (int k = 0; k < n; k++) {
        const float p = w[k] > w[k + 1] ? w[k] : w[k + 1], q = w[k + 2] > w[k + 3] ? w[k + 2] : w[k + 3], r = w[k + 4] > w[k + 5] ? w[k + 4] : w[k + 5];
        const float t = p > q ? p : q, u = r > w[k + 6] ? r : w[k + 6];
        o[k] = a[k] + (t > u ? t : u);
    }
    double sum = 0;
    for (int k = 0; k < n; k++) sum += o[k];
    return sum;
}
DECT2_AVX2_DISPATCH(inline double, joinHalves, (const float* a, const float* b, float* o, int n), (a, b, o, n))

// ---- the interpolator: o[i] = the signal at x0 + i dx (x0 >= 0, counted from b[0]) for i < n, with the phase rounded to 1/256 of a sample.
// It reads b[floor(x) - 7 .. floor(x) + 9].
#if defined(__has_builtin)
#if __has_builtin(__builtin_shufflevector)
#define DECT2_MAC_TRANSPOSE 1
#endif
#endif
DECT2_SIMD_BODY void interpolateBody(const float* b, const float* tab, double x0, double dx, float* o, int n) {
    const Vec4d ramp = {0, 1, 2, 3};
    b -= kTaps / 2 - 1;
    for (int i = 0; i < n; i += 4) {
        const Vec4i pos = __builtin_convertvector(((ramp + (double)i) * dx + x0) * (double)kPhases + 0.5, Vec4i);
        int32_t q[4]; std::memcpy(q, &pos, sizeof q);
        Vec4f s[4];
        for (int j = 0; j < 4; j++) {
            const float *w = b + q[j] / kPhases, *h = tab + (size_t)(q[j] & (kPhases - 1)) * kTaps;
            Vec8f w0, w1, h0, h1;
            DECT2_VEC_LOAD(w0, w); DECT2_VEC_LOAD(w1, w + 8); DECT2_VEC_LOAD(h0, h); DECT2_VEC_LOAD(h1, h + 8);
            const Vec8f a = w0 * h0 + w1 * h1;
            Vec4f half[2]; std::memcpy(half, &a, sizeof half);
            s[j] = half[0] + half[1];
        }
        float r[4];
#ifdef DECT2_MAC_TRANSPOSE
        const Vec4f a = __builtin_shufflevector(s[0], s[1], 0, 1, 4, 5) + __builtin_shufflevector(s[0], s[1], 2, 3, 6, 7);
        const Vec4f c = __builtin_shufflevector(s[2], s[3], 0, 1, 4, 5) + __builtin_shufflevector(s[2], s[3], 2, 3, 6, 7);
        const Vec4f t = __builtin_shufflevector(a, c, 0, 2, 4, 6) + __builtin_shufflevector(a, c, 1, 3, 5, 7);
        std::memcpy(r, &t, sizeof r);
#else
        for (int j = 0; j < 4; j++) r[j] = (s[j][0] + s[j][2]) + (s[j][1] + s[j][3]);
#endif
        if (i + 4 <= n) std::memcpy(o + i, r, sizeof r);
        else for (int j = 0; i + j < n; j++) o[i + j] = r[j];
    }
}
DECT2_AVX2_DISPATCH(inline void, interpolate, (const float* b, const float* tab, double x0, double dx, float* o, int n), (b, tab, x0, dx, o, n))

// v[i] = (v[i] - off) / gain + 0.5
DECT2_SIMD_BODY void levelBody(float* v, int n, float off, float gain) { for (int i = 0; i < n; i++) v[i] = (v[i] - off) / gain + 0.5f; }
DECT2_AVX2_DISPATCH(inline void, level, (float* v, int n, float off, float gain), (v, n, off, gain))

// ---- the picture: a row stretched to the picture's width, o[x] = (r between i[x] and i[x] + 1 - off) * scale
DECT2_SIMD_BODY void stretchRowBody(const float* r, const int* i, const float* f, float off, float scale, float* o, int n) {
    for (int x = 0; x < n; x++) { const float a = r[i[x]]; o[x] = (a + (r[i[x] + 1] - a) * f[x] - off) * scale; }
}
DECT2_AVX2_DISPATCH(inline void, stretchRow, (const float* r, const int* i, const float* f, float off, float scale, float* o, int n), (r, i, f, off, scale, o, n))

// One row of RGBA, n a multiple of 8: Y as shown (0..1), U the mean of u0 and u1 (+0.5, times su), V likewise
DECT2_SIMD_BODY void colourRowBody(const float* y, const float* u0, const float* u1, const float* v0, const float* v1, float su, float sv, uint8_t* px, int n) {
    const Vec8f zero = {}, one = zero + 1.f;
    const auto q = [&](Vec8f v, Vec8i& out) __attribute__((always_inline)) {
        v = (Vec8f)((Vec8i)v & ~((Vec8i)v >> 31));
        v = DECT2_MAC_PICK(DECT2_MAC_LESS(one, v), one, v);
        out = __builtin_convertvector(v * 255.f + 0.5f, Vec8i);
    };
    for (int x = 0; x + 8 <= n; x += 8) {
        Vec8f Y, a0, a1, b0, b1;
        DECT2_VEC_LOAD(Y, y + x); DECT2_VEC_LOAD(a0, u0 + x); DECT2_VEC_LOAD(a1, u1 + x); DECT2_VEC_LOAD(b0, v0 + x); DECT2_VEC_LOAD(b1, v1 + x);
        const Vec8f by = (0.5f * (a0 + a1) - 0.5f) * su, ry = (0.5f * (b0 + b1) - 0.5f) * sv;
        const Vec8f gy = -(0.299f * ry + 0.114f * by) * (1.f / 0.587f);
        Vec8i r, g, b;
        q(Y + ry, r); q(Y + gy, g); q(Y + by, b);
        const Vec8i p = r | (g << 8) | (b << 16) | (Vec8i{} + (int32_t)0xff000000);
        std::memcpy(px + 4 * x, &p, sizeof p);
    }
}
DECT2_AVX2_DISPATCH(inline void, colourRow, (const float* y, const float* u0, const float* u1, const float* v0, const float* v1, float su, float sv, uint8_t* px, int n), (y, u0, u1, v0, v1, su, sv, px, n))

#undef DECT2_MAC_LESS
#undef DECT2_MAC_PICK
#undef DECT2_MAC_ABS
#undef DECT2_MAC_TRANSPOSE

} // namespace macvec
} // namespace dect2
