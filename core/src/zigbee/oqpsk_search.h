// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The 802.15.4 O-QPSK preamble search in blocks (zigbee_rx.cpp): the chip decisions as one bit per sample, and the count of wrong chips against the
// preamble symbol for 64 samples at a time with logic operations on whole words.
#pragma once
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstddef>
#include <cstdint>
#if defined(__SSE2__) && !defined(DECT2_NO_SIMD)
#include <emmintrin.h>
#elif defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#endif

namespace dect2 {
namespace oqpsk {

// The kernels are written for a set K of vector types: eight values in the AVX2 copy, four elsewhere. GCC takes a vector that is wider than the
// registers through memory, and comparisons of it apart into single values. U is the same type in memory, at any address.
typedef float Vec4f __attribute__((vector_size(16)));
typedef int32_t Vec4i __attribute__((vector_size(16)));
struct Four {
    typedef Vec4f V;
    typedef Vec4i I;
    typedef float U __attribute__((vector_size(16), aligned(4), may_alias));
    typedef uint64_t W __attribute__((vector_size(16)));
    static inline __attribute__((always_inline)) void split(V& re, V& im, const V& a, const V& b) { re = __builtin_shufflevector(a, b, 0, 2, 4, 6); im = __builtin_shufflevector(a, b, 1, 3, 5, 7); }
    static inline __attribute__((always_inline)) void join(V& a, V& b, const V& re, const V& im) { a = __builtin_shufflevector(re, im, 0, 4, 1, 5); b = __builtin_shufflevector(re, im, 2, 6, 3, 7); }
    static inline __attribute__((always_inline)) void swap(V& o, const V& a) { o = __builtin_shufflevector(a, a, 1, 0, 3, 2); }
};
struct Eight {
    typedef Vec8f V;
    typedef int32_t I __attribute__((vector_size(32)));
    typedef float U __attribute__((vector_size(32), aligned(4), may_alias));
    typedef uint64_t W __attribute__((vector_size(32)));
    static inline __attribute__((always_inline)) void split(V& re, V& im, const V& a, const V& b) { re = __builtin_shufflevector(a, b, 0, 2, 4, 6, 8, 10, 12, 14); im = __builtin_shufflevector(a, b, 1, 3, 5, 7, 9, 11, 13, 15); }
    static inline __attribute__((always_inline)) void join(V& a, V& b, const V& re, const V& im) { a = __builtin_shufflevector(re, im, 0, 8, 1, 9, 2, 10, 3, 11); b = __builtin_shufflevector(re, im, 4, 12, 5, 13, 6, 14, 7, 15); }
    static inline __attribute__((always_inline)) void swap(V& o, const V& a) { o = __builtin_shufflevector(a, a, 1, 0, 3, 2, 5, 4, 7, 6); }
};
#define OQPSK_LOAD(p) (*(const typename K::U*)(p))
#define OQPSK_STORE(p, v) (*(typename K::U*)(p) = (v))
#define OQPSK_PICK(m, a, b) ((V)(((I)(a) & (m)) | ((I)(b) & ~(m))))
#if defined(DECT2_X86_DISPATCH)
#define OQPSK_DISPATCH(ret, name, params, args) \
    DECT2_AVX2_TARGET static ret name##Avx2 params { return name##Body<::dect2::oqpsk::Eight> args; } \
    inline ret name params { if (::dect2::cpuHasAvx2()) return name##Avx2 args; return name##Body<::dect2::oqpsk::Four> args; }
#else
#define OQPSK_DISPATCH(ret, name, params, args) \
    inline ret name params { return name##Body<::dect2::oqpsk::Four> args; }
#endif

constexpr int kLag = 4;          // samples per chip
constexpr int kMean = 128;       // the running mean the chips are sliced against: 32 chips
constexpr int kWord = 64;        // samples per word of decisions; the block length of everything here
constexpr float kOne = 1048576.f;   // the phase steps as whole numbers (2^-20 rad): their running sum is exact and never drifts

DECT2_SIMD_BODY void roots(float* p, int n) {   // in place, n a multiple of 4
#if defined(__SSE2__) && !defined(DECT2_NO_SIMD)
    for (int i = 0; i < n; i += 4) _mm_storeu_ps(p + i, _mm_sqrt_ps(_mm_loadu_ps(p + i)));
#elif defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
    for (int i = 0; i < n; i += 4) vst1q_f32(p + i, vsqrtq_f32(vld1q_f32(p + i)));
#else
    for (int i = 0; i < n; i++) p[i] = std::sqrt(p[i]);
#endif
}

DECT2_SIMD_BODY uint32_t signs16(const int32_t* a) {   // bit i set where a[i] < 0, i < 16
#if defined(__SSE2__) && !defined(DECT2_NO_SIMD)
    const __m128i* p = (const __m128i*)a;
    const __m128i l = _mm_packs_epi32(_mm_loadu_si128(p), _mm_loadu_si128(p + 1)), h = _mm_packs_epi32(_mm_loadu_si128(p + 2), _mm_loadu_si128(p + 3));
    return (uint32_t)_mm_movemask_epi8(_mm_packs_epi16(l, h));
#elif defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
    static const uint8_t w[16] = {1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128};
    const int16x8_t l = vuzp2q_s16(vreinterpretq_s16_s32(vld1q_s32(a)), vreinterpretq_s16_s32(vld1q_s32(a + 4)));
    const int16x8_t h = vuzp2q_s16(vreinterpretq_s16_s32(vld1q_s32(a + 8)), vreinterpretq_s16_s32(vld1q_s32(a + 12)));
    const uint8x16_t s = vandq_u8(vreinterpretq_u8_s8(vshrq_n_s8(vuzp2q_s8(vreinterpretq_s8_s16(l), vreinterpretq_s8_s16(h)), 7)), vld1q_u8(w));
    return (uint32_t)vaddv_u8(vget_low_u8(s)) | (uint32_t)vaddv_u8(vget_high_u8(s)) << 8;
#else
    uint32_t m = 0;
    for (int i = 0; i < 16; i++) m |= (uint32_t)(a[i] < 0) << i;
    return m;
#endif
}

// The chip decisions of nw words of 64 samples. re / im: the samples, the kLag before them in front. q: kMean phase steps from the call before, then
// room for the new ones. sum: the sum of the last kMean steps. bits[w] bit i: the phase step over one chip that ends at sample 64 w + i lies above
// the mean of the last kMean steps. avg follows the mean size of the chip product (one pole, 1/256); anchor[w] is its value before word w, decay[i]
// the weight of sample i in the value after a word, keep the weight of the value before it.
template <class K>
DECT2_SIMD_BODY void sliceBody(const float* re, const float* im, size_t nw, int32_t* q, uint32_t& sum, uint64_t* bits, float& avg, float* anchor,
                               const float* decay, float keep) {
    using V = typename K::V;
    using I = typename K::I;
    constexpr int N = sizeof(V) / sizeof(float);
    const V zero = {}, halfPi = zero + 1.57079632679f, onePi = zero + 3.14159265359f, tiny = zero + 1e-37f;
    for (size_t w = 0; w < nw; w++) {
        const float *r = re + w * kWord, *m = im + w * kWord;
        int32_t* qw = q + kMean + w * kWord;
        V acc = zero;
        for (int i = 0; i < kWord; i += N) {   // the angle of dsp/fast_phase.h; the signs of differences stand for comparisons
            const V ar = OQPSK_LOAD(r + i - kLag), ai = OQPSK_LOAD(m + i - kLag), br = OQPSK_LOAD(r + i), bi = OQPSK_LOAD(m + i);
            const V yy = bi * ar - br * ai, xx = br * ar + bi * ai + zero;   // + zero: no minus zero at a zero sample
            const V ax = (V)((I)xx & INT32_MAX), ay = (V)((I)yy & INT32_MAX);
            const I steep = (I)(ax - ay) >> 31, left = (I)xx >> 31;
            const V hi = OQPSK_PICK(steep, ay, ax), lo = OQPSK_PICK(steep, ax, ay);
            const V a = lo / (hi + tiny), s = a * a;
            V v = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
            v = OQPSK_PICK(steep, halfPi - v, v);
            v = OQPSK_PICK(left, onePi - v, v);
            v = (V)((I)v ^ ((I)yy & INT32_MIN));
            const I vi = __builtin_convertvector(v * kOne, I);
            std::memcpy(qw + i, &vi, sizeof vi);
            float mag[N];
            OQPSK_STORE(mag, xx * xx + yy * yy);
            roots(mag, N);
            acc += OQPSK_LOAD(mag) * OQPSK_LOAD(decay + i);
        }
        anchor[w] = avg;
        float l[N], total = 0;
        OQPSK_STORE(l, acc);
        for (int i = 0; i < N; i++) total += l[i];
        avg = avg * keep + total;
        // the running sum of the last kMean steps, four at a time, against kMean times the step: both stay below 2^30
        int32_t under[kWord];
        Vec4i run = Vec4i{} + (int32_t)sum;
        for (int i = 0; i < kWord; i += 4) {
            const Vec4i none = {};
            Vec4i d, old;
            std::memcpy(&d, qw + i, sizeof d); std::memcpy(&old, qw + i - kMean, sizeof old);
            const Vec4i step = d * kMean;
            d -= old;
            d += __builtin_shufflevector(none, d, 0, 4, 5, 6);
            d += __builtin_shufflevector(none, d, 0, 1, 4, 5);
            d += run;
            run = __builtin_shufflevector(d, d, 3, 3, 3, 3);
            d -= step;
            std::memcpy(under + i, &d, sizeof d);
        }
        sum = (uint32_t)run[0];
        uint64_t b = 0;
        for (int i = 0; i < kWord; i += 16) b |= (uint64_t)signs16(under + i) << i;
        bits[w] = b;
    }
    std::memmove(q, q + nw * kWord, sizeof(int32_t) * kMean);
}
OQPSK_DISPATCH(void, slice, (const float* re, const float* im, size_t nw, int32_t* q, uint32_t& sum, uint64_t* bits, float& avg, float* anchor, const float* decay, float keep), (re, im, nw, q, sum, bits, avg, anchor, decay, keep))

// Where the last 32 chips differ from `ref` (its bit k: the chip k before the newest) in at most 7 places: out[w] bit i for the chips that end at
// sample 64 w + i. bits needs the two words before in front. The 32 comparisons are added with carry-save adders: a sum is 7 or less exactly when
// none of the four groups of eight carries into the eights.
template <class V>
DECT2_SIMD_BODY void matchWords(const uint64_t* bits, uint32_t ref, uint64_t* out) {
    const auto csa = [](V& h, V& l, const V& a, const V& b, const V& c) __attribute__((always_inline)) { const V u = a ^ b, k = (a & b) | (u & c); l = u ^ c; h = k; };
    const auto chip = [&](V& a, int k) __attribute__((always_inline)) {   // (by reference: returning a vector would depend on the target)
        const int back = kLag * k / kWord, sh = kLag * k % kWord;
        V b;
        std::memcpy(&a, bits - back, sizeof a);
        if (sh) { std::memcpy(&b, bits - back - 1, sizeof b); a = (a << sh) | (b >> (kWord - sh)); }
        if (ref >> k & 1) a = ~a;
    };
    V ones = {}, twos = {}, fours = {}, over = {};
    for (int g = 0; g < 32; g += 8) {
        V ta, tb, fa, fb, e, c[8];
        for (int j = 0; j < 8; j++) chip(c[j], g + j);
        csa(ta, ones, ones, c[0], c[1]); csa(tb, ones, ones, c[2], c[3]); csa(fa, twos, twos, ta, tb);
        csa(ta, ones, ones, c[4], c[5]); csa(tb, ones, ones, c[6], c[7]); csa(fb, twos, twos, ta, tb);
        csa(e, fours, fours, fa, fb);
        over |= e;
    }
    over = ~over;
    std::memcpy(out, &over, sizeof over);
}
template <class K>
DECT2_SIMD_BODY void matchBody(const uint64_t* bits, uint32_t ref, uint64_t* out, size_t nw) {
    size_t w = 0;
    constexpr size_t N = sizeof(typename K::W) / 8;
    for (; w + N <= nw; w += N) matchWords<typename K::W>(bits + w, ref, out + w);
    for (; w < nw; w++) matchWords<uint64_t>(bits + w, ref, out + w);
}
OQPSK_DISPATCH(void, match, (const uint64_t* bits, uint32_t ref, uint64_t* out, size_t nw), (bits, ref, out, nw))

// The scores of the 16 symbols: sc[s] = the sum of d[n][s] v[n] over the chips n = 1 .. 31
template <class K>
DECT2_SIMD_BODY void scoresBody(const float (*d)[16], const float* v, float* sc) {
    using V = typename K::V;
    constexpr int N = sizeof(V) / sizeof(float);
    for (int k = 0; k < 16; k += 2 * N) {
        V a = {}, b = {};
        for (int n = 1; n < 32; n++) { a += OQPSK_LOAD(d[n] + k) * v[n]; b += OQPSK_LOAD(d[n] + k + N) * v[n]; }
        OQPSK_STORE(sc + k, a); OQPSK_STORE(sc + k + N, b);
    }
}
OQPSK_DISPATCH(void, scores, (const float (*d)[16], const float* v, float* sc), (d, v, sc))

// n complex samples split into re / im and turned by tr / ti times the phase (pr, pi); returns the sum of their squares, not finite when a sample is not
template <class K>
DECT2_SIMD_BODY float mixBody(const float* x, const float* tr, const float* ti, float pr, float pi, float* re, float* im, size_t n) {
    using V = typename K::V;
    constexpr size_t N = sizeof(V) / sizeof(float);
    size_t i = 0;
    V p = {};
    for (; i + N <= n; i += N) {
        const V a = OQPSK_LOAD(x + 2 * i), b = OQPSK_LOAD(x + 2 * i + N);
        V xr, xi;
        K::split(xr, xi, a, b);
        p += xr * xr + xi * xi;
        if (tr) {
            const V r = OQPSK_LOAD(tr + i), m = OQPSK_LOAD(ti + i), lr = r * pr - m * pi, li = r * pi + m * pr, t = xr * lr - xi * li;
            xi = xr * li + xi * lr; xr = t;
        }
        OQPSK_STORE(re + i, xr); OQPSK_STORE(im + i, xi);
    }
    float pw[N], total = 0;
    OQPSK_STORE(pw, p);
    for (size_t k = 0; k < N; k++) total += pw[k];
    for (; i < n; i++) {
        float xr = x[2 * i], xi = x[2 * i + 1];
        total += xr * xr + xi * xi;
        if (tr) { const float lr = tr[i] * pr - ti[i] * pi, li = tr[i] * pi + ti[i] * pr, t = xr * lr - xi * li; xi = xr * li + xi * lr; xr = t; }
        re[i] = xr; im[i] = xi;
    }
    return total;
}
OQPSK_DISPATCH(float, mix, (const float* x, const float* tr, const float* ti, float pr, float pi, float* re, float* im, size_t n), (x, tr, ti, pr, pi, re, im, n))

// Two outputs for every input: y[m] = the sum of h[t] x[m + t] over t < nT, o[2 m] = y[m] and o[2 m + 1] = (y[m] + y[m + 1]) / 2, for m < n
template <class K>
DECT2_SIMD_BODY void doubleRateBody(const float* x, const float* h, int nT, float* o, size_t n) {
    using V = typename K::V;
    constexpr size_t N = sizeof(V) / sizeof(float), kPart = 256;
    float y[kPart + 1];
    for (size_t at = 0; at < n; at += kPart) {
        const size_t c = n - at < kPart ? n - at : kPart;
        const float* p = x + at;
        size_t m = 0;
        for (; m + 4 * N <= c; m += 4 * N) {
            V a0 = {}, a1 = {}, a2 = {}, a3 = {};
            for (int t = 0; t < nT; t++) {
                const float* q = p + m + t;
                const V k = V{} + h[t];
                a0 += OQPSK_LOAD(q) * k; a1 += OQPSK_LOAD(q + N) * k; a2 += OQPSK_LOAD(q + 2 * N) * k; a3 += OQPSK_LOAD(q + 3 * N) * k;
            }
            OQPSK_STORE(y + m, a0); OQPSK_STORE(y + m + N, a1); OQPSK_STORE(y + m + 2 * N, a2); OQPSK_STORE(y + m + 3 * N, a3);
        }
        for (; m <= c; m++) { float a = 0; for (int t = 0; t < nT; t++) a += p[m + (size_t)t] * h[t]; y[m] = a; }
        float* w = o + 2 * at;
        for (m = 0; m + N <= c; m += N) {
            const V a = OQPSK_LOAD(y + m), b = (a + OQPSK_LOAD(y + m + 1)) * 0.5f;
            V l, r;
            K::join(l, r, a, b);
            OQPSK_STORE(w + 2 * m, l); OQPSK_STORE(w + 2 * m + N, r);
        }
        for (; m < c; m++) { w[2 * m] = y[m]; w[2 * m + 1] = 0.5f * (y[m] + y[m + 1]); }
    }
}
OQPSK_DISPATCH(void, doubleRate, (const float* x, const float* h, int nT, float* o, size_t n), (x, h, nT, o, n))

} // namespace oqpsk
} // namespace dect2
