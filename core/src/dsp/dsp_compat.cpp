// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"
#if defined(DECT2_X86_DISPATCH)
#include <immintrin.h>
#endif
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <vector>

#if defined(__APPLE__) && !defined(DECT2_PORTABLE)
#define DECT2_USE_ACCELERATE 1
#include <Accelerate/Accelerate.h>
#include <algorithm>
#endif

namespace dect2 {

// Short filters (the channel-estimate interpolators have 16 taps): eight outputs at a time, one broadcast tap against eight
// neighbouring inputs per step, instead of one dot product (with its reduction and call overhead) per output.
// Thirty-two outputs at a time first: each output is still one running sum over the taps in order (the same value bit for bit), but eight vector
// sums run side by side instead of two, so the chain of dependent multiply-adds (16 deep) no longer sets the speed.
DECT2_SIMD_BODY void convCorrShortBody(const float* a, const float* f, float* c, int strideC, int n, int p) {
    int i = 0;
    for (; i + 32 <= n; i += 32) {
        float acc[32];
        Vec8f s0 = {}, s1 = {}, s2 = {}, s3 = {};
        const float* x = a + i;
        for (int k = 0; k < p; k++) {
            const float fk = f[k];
            Vec8f x0, x1, x2, x3;
            DECT2_VEC_LOAD(x0, x + k); DECT2_VEC_LOAD(x1, x + k + 8); DECT2_VEC_LOAD(x2, x + k + 16); DECT2_VEC_LOAD(x3, x + k + 24);
            s0 += fk * x0; s1 += fk * x1; s2 += fk * x2; s3 += fk * x3;
        }
        DECT2_VEC_STORE(acc, s0); DECT2_VEC_STORE(acc + 8, s1); DECT2_VEC_STORE(acc + 16, s2); DECT2_VEC_STORE(acc + 24, s3);
        float* o = c + (size_t)i * strideC;   // (a pointer stepped by the stride: no address multiply per store)
        if (strideC == 1) std::memcpy(o, acc, sizeof acc);
        else for (int l = 0; l < 32; l++) { *o = acc[l]; o += strideC; }
    }
    for (; i + 8 <= n; i += 8) {
        Vec8f acc = {};
        const float* x = a + i;
        for (int k = 0; k < p; k++) { Vec8f v; DECT2_VEC_LOAD(v, x + k); acc += f[k] * v; }
        for (int l = 0; l < 8; l++) c[(size_t)(i + l) * strideC] = acc[l];
    }
    for (; i < n; i++) {
        float s = 0;
        for (int k = 0; k < p; k++) s += f[k] * a[i + k];
        c[(size_t)i * strideC] = s;
    }
}
DECT2_AVX2_DISPATCH(void, convCorrShort, (const float* a, const float* f, float* c, int strideC, int n, int p), (a, f, c, strideC, n, p))

#ifdef DECT2_USE_ACCELERATE

void fftSplit(float* re, float* im, int log2n, bool inverse) {
    static std::atomic<FFTSetup> setups[24];
    FFTSetup s = setups[log2n].load(std::memory_order_acquire);
    if (!s) {
        FFTSetup fresh = vDSP_create_fftsetup(log2n, kFFTRadix2);
        FFTSetup expected = nullptr;
        if (setups[log2n].compare_exchange_strong(expected, fresh)) s = fresh;
        else { vDSP_destroy_fftsetup(fresh); s = expected; }
    }
    DSPSplitComplex sc{re, im};
    vDSP_fft_zip(s, &sc, 1, log2n, inverse ? FFT_INVERSE : FFT_FORWARD);
}
void convCorr(const float* a, const float* f, float* c, int strideC, int n, int p) {
    if (p <= 32) convCorrShort(a, f, c, strideC, n, p);
    else vDSP_conv(a, 1, f, 1, c, strideC, (vDSP_Length)n, (vDSP_Length)p);
}
void desamp(const float* a, int decim, const float* f, float* c, int n, int p) { vDSP_desamp(a, decim, f, c, (vDSP_Length)n, (vDSP_Length)p); }
void hannWindowNorm(float* w, int n) { vDSP_hann_window(w, n, vDSP_HANN_NORM); }
void syrkLowerT(const float* x, int rows, int n, float* a) { cblas_ssyrk(CblasRowMajor, CblasLower, CblasTrans, n, rows, 1.f, x, n, 0.f, a, n); }
void gemvT(const float* x, int rows, int n, const float* t, float* b) { cblas_sgemv(CblasRowMajor, CblasTrans, rows, n, 1.f, x, n, t, 1, 0.f, b, 1); }

#else  // ------------------------------------------------------------------ portable versions

// NEON stage passes for the FFT
#if defined(__ARM_NEON) && defined(__GNUC__) && !defined(DECT2_NO_SIMD)
#define DECT2_FFT_NEON 1
#include <arm_neon.h>
#else
#define DECT2_FFT_NEON 0
#endif

namespace {
// Radix-2 decimation in time on split arrays. Twiddles are stored per stage (contiguous) so that the butterfly loops vectorise.
struct Plan {
    int n = 0;
    std::vector<uint32_t> rev;
    std::vector<float> wr, wi;   // stage with half-length h uses entries [h - 1, 2h - 1)
    explicit Plan(int log2n) : n(1 << log2n), rev(n), wr(n), wi(n) {
        for (int i = 0; i < n; i++) {
            uint32_t r = 0;
            for (int b = 0; b < log2n; b++) if (i & (1 << b)) r |= 1u << (log2n - 1 - b);
            rev[i] = r;
        }
        for (int h = 1; h < n; h <<= 1)
            for (int k = 0; k < h; k++) {
                const double a = -M_PI * k / h;
                wr[h - 1 + k] = (float)std::cos(a);
                wi[h - 1 + k] = (float)std::sin(a);
            }
    }
};

const Plan& planFor(int log2n) {
    static std::atomic<Plan*> plans[24];
    static std::mutex mu;
    Plan* p = plans[log2n].load(std::memory_order_acquire);
    if (p) return *p;
    std::lock_guard<std::mutex> lk(mu);
    p = plans[log2n].load(std::memory_order_relaxed);
    if (!p) { p = new Plan(log2n); plans[log2n].store(p, std::memory_order_release); }   // plans live for the whole run
    return *p;
}

// A long transform is done block by block first (the stages that stay within a block of 2^12 .. 2^14 values, which the processor's cache holds), then
// three stages per pass over the whole of it. The order of the butterflies does not change their results.
inline int fftBlock(int n) {
    int up = 0;
    while ((n >> up) > (1 << 14)) up += 3;
    return n >> up;
}

#if DECT2_FFT_NEON
// The stages from half-length 4 on, two or three per pass over the data instead of one: for a block of 8 h values, the 8 values
// j + m h (m = 0..7) only meet each other in the stages h, 2h and 4h, so they are loaded once (four j at a time), go through the three
// stages in registers and are stored once. In each butterfly the first product of tr = wr br - wi bi and of ti = wr bi + wi br is fused and the
// second rounded, with every compiler (and in the AVX2 copy below), so all builds give the same bits; tests/dsp/test_fft_bits.cpp.
// Fewer loads and stores per butterfly (5 passes instead of 13 for 32768 points).
static inline void bfly(float32x4_t& ar, float32x4_t& ai, float32x4_t& br, float32x4_t& bi, float32x4_t wr, float32x4_t wi) {
    const float32x4_t tr = vfmaq_f32(vnegq_f32(vmulq_f32(wi, bi)), wr, br);
    const float32x4_t ti = vfmaq_f32(vmulq_f32(wi, br), wr, bi);
    br = vsubq_f32(ar, tr); bi = vsubq_f32(ai, ti);
    ar = vaddq_f32(ar, tr); ai = vaddq_f32(ai, ti);
}

template <int S>   // S stages (1..3) in one pass, starting at half-length h
static void stagesPass(float* __restrict re, float* __restrict im, int n, int h, const float* wr, const float* wi) {
    constexpr int R = 1 << S;
    for (int i = 0; i < n; i += R * h)
        for (int j = 0; j < h; j += 4) {
            float32x4_t xr[R], xi[R];
            for (int m = 0; m < R; m++) { xr[m] = vld1q_f32(re + i + j + m * h); xi[m] = vld1q_f32(im + i + j + m * h); }
            for (int s = 0; s < S; s++) {
                const int H = h << s, d = 1 << s;   // this stage pairs rows m and m + d (m with bit s clear); half-length H
                for (int m = 0; m < R; m++) {
                    if (m & d) continue;
                    const int k = H - 1 + j + (m & (d - 1)) * h;   // the twiddle of position j + (m mod d) h within the 2H group
                    bfly(xr[m], xi[m], xr[m + d], xi[m + d], vld1q_f32(wr + k), vld1q_f32(wi + k));
                }
            }
            for (int m = 0; m < R; m++) { vst1q_f32(re + i + j + m * h, xr[m]); vst1q_f32(im + i + j + m * h, xi[m]); }
        }
}

static void fftStagesNeon(float* re, float* im, int n, int h, const float* wr, const float* wi) {
    while (h < n) {
        if (8 * h <= n) { stagesPass<3>(re, im, n, h, wr, wi); h *= 8; }
        else if (4 * h <= n) { stagesPass<2>(re, im, n, h, wr, wi); h *= 4; }
        else { stagesPass<1>(re, im, n, h, wr, wi); h *= 2; }
    }
}
#else
// The same passes in plain C++ (x86: compiled into the baseline and the AVX2 copy of forward()). The butterfly is written exactly as in
// the one-stage loop, so each compiler contracts it the same way (checked: the same bits, tests/dsp/test_fft_bits.cpp); the j loop vectorises.
template <int S>
DECT2_SIMD_BODY void stagesPassGeneric(float* __restrict re, float* __restrict im, int n, int h, const float* __restrict wr, const float* __restrict wi) {
    constexpr int R = 1 << S;
    for (int i = 0; i < n; i += R * h)
        for (int j = 0; j < h; j++) {
            float xr[R], xi[R];
            for (int m = 0; m < R; m++) { xr[m] = re[i + j + m * h]; xi[m] = im[i + j + m * h]; }
            for (int s = 0; s < S; s++) {
                const int H = h << s, d = 1 << s;
                for (int m = 0; m < R; m++) {
                    if (m & d) continue;
                    const int k = H - 1 + j + (m & (d - 1)) * h;
                    const float tr = wr[k] * xr[m + d] - wi[k] * xi[m + d];
                    const float ti = wr[k] * xi[m + d] + wi[k] * xr[m + d];
                    xr[m + d] = xr[m] - tr; xi[m + d] = xi[m] - ti;
                    xr[m] += tr; xi[m] += ti;
                }
            }
            for (int m = 0; m < R; m++) { re[i + j + m * h] = xr[m]; im[i + j + m * h] = xi[m]; }
        }
}
#endif

#if DECT2_FFT_NEON && defined(__aarch64__)
#define DECT2_FFT_A64 1
// 64-bit ARM: the same butterflies with the same rounding as above, but
//  - the bit reversal and the stages 1, 2 and 4 are one pass from the caller's arrays to the scratch: the 8 rows that meet in these stages lie n / 8
//    apart in the input, so four columns are worked on at a time and turned round on the way out;
//  - the next pass goes from the scratch back to the caller's arrays, block by block, so nothing is copied;
//  - every row has its own variable. GCC keeps an array of rows (stagesPass) in memory and stores and loads it between the stages.
struct Row { float32x4_t r, i; };
struct Twd { float32x4_t r, i, ni; };   // cos, sin, -sin
static inline __attribute__((always_inline)) Row rowLd(const float* re, const float* im) { return {vld1q_f32(re), vld1q_f32(im)}; }
static inline __attribute__((always_inline)) void rowSt(float* re, float* im, Row x) { vst1q_f32(re, x.r); vst1q_f32(im, x.i); }
static inline __attribute__((always_inline)) Twd twLd(const float* wr, const float* wi) { const float32x4_t i = vld1q_f32(wi); return {vld1q_f32(wr), i, vnegq_f32(i)}; }
static inline __attribute__((always_inline)) void sumDiff(Row& a, Row& b, float32x4_t tr, float32x4_t ti) {
    b.r = vsubq_f32(a.r, tr); b.i = vsubq_f32(a.i, ti);
    a.r = vaddq_f32(a.r, tr); a.i = vaddq_f32(a.i, ti);
}
static inline __attribute__((always_inline)) void bf(Row& a, Row& b, const Twd& w) {
    sumDiff(a, b, vfmaq_f32(vmulq_f32(w.ni, b.i), w.r, b.r), vfmaq_f32(vmulq_f32(w.i, b.r), w.r, b.i));
}
template <int L>   // one twiddle (lane L) for all four columns
static inline __attribute__((always_inline)) void bfLane(Row& a, Row& b, const Twd& w) {
    sumDiff(a, b, vfmaq_laneq_f32(vmulq_laneq_f32(b.i, w.ni, L), b.r, w.r, L), vfmaq_laneq_f32(vmulq_laneq_f32(b.r, w.i, L), b.i, w.r, L));
}
static inline __attribute__((always_inline)) void turn(float32x4_t& a, float32x4_t& b, float32x4_t& c, float32x4_t& d) {   // 4 x 4 transposition
    const float64x2_t p = vreinterpretq_f64_f32(vtrn1q_f32(a, b)), q = vreinterpretq_f64_f32(vtrn2q_f32(a, b));
    const float64x2_t s = vreinterpretq_f64_f32(vtrn1q_f32(c, d)), t = vreinterpretq_f64_f32(vtrn2q_f32(c, d));
    a = vreinterpretq_f32_f64(vtrn1q_f64(p, s)); b = vreinterpretq_f32_f64(vtrn1q_f64(q, t));
    c = vreinterpretq_f32_f64(vtrn2q_f64(p, s)); d = vreinterpretq_f32_f64(vtrn2q_f64(q, t));
}

static inline __attribute__((always_inline)) float32x4_t lows(float32x4_t a, float32x4_t b) { return vcombine_f32(vget_low_f32(a), vget_low_f32(b)); }
static inline __attribute__((always_inline)) float32x4_t highs(float32x4_t a, float32x4_t b) { return vcombine_f32(vget_high_f32(a), vget_high_f32(b)); }
static inline __attribute__((always_inline)) Twd twPair(const float* wr, const float* wi) {   // the stage of half-length 2, twice
    const float32x2_t r = vld1_f32(wr + 1), i = vld1_f32(wi + 1);
    return {vcombine_f32(r, r), vcombine_f32(i, i), vnegq_f32(vcombine_f32(i, i))};
}
static void fft4A64(float* re, float* im, const float* wr, const float* wi) {
    const Row x = rowLd(re, im);
    Row a = {lows(x.r, x.r), lows(x.i, x.i)}, b = {highs(x.r, x.r), highs(x.i, x.i)};
    sumDiff(a, b, b.r, b.i);
    Row c = {vzip1q_f32(a.r, b.r), vzip1q_f32(a.i, b.i)}, d = {highs(c.r, c.r), highs(c.i, c.i)};
    bf(c, d, twPair(wr, wi));
    rowSt(re, im, {lows(c.r, d.r), lows(c.i, d.i)});
}
static void fft8A64(float* re, float* im, const float* wr, const float* wi) {
    Row a = rowLd(re, im), b = rowLd(re + 4, im + 4);
    sumDiff(a, b, b.r, b.i);
    Row c = {vzip1q_f32(a.r, b.r), vzip1q_f32(a.i, b.i)}, d = {vzip2q_f32(a.r, b.r), vzip2q_f32(a.i, b.i)};
    bf(c, d, twPair(wr, wi));
    a = {lows(c.r, d.r), lows(c.i, d.i)}; b = {highs(c.r, d.r), highs(c.i, d.i)};
    bf(a, b, twLd(wr + 3, wi + 3));
    rowSt(re, im, a); rowSt(re + 4, im + 4, b);
}
static void fft16A64(float* re, float* im, const float* wr, const float* wi) {
    const Twd w2 = twLd(wr + 1, wi + 1), w4 = twLd(wr + 3, wi + 3), w8 = twLd(wr + 7, wi + 7), w8b = twLd(wr + 11, wi + 11);
    Row a = rowLd(re, im), b = rowLd(re + 8, im + 8), c = rowLd(re + 4, im + 4), d = rowLd(re + 12, im + 12);
    sumDiff(a, b, b.r, b.i); sumDiff(c, d, d.r, d.i);
    bfLane<0>(a, c, w2); bfLane<1>(b, d, w2);
    turn(a.r, b.r, c.r, d.r); turn(a.i, b.i, c.i, d.i);   // now the values 0..3, 8..11, 4..7, 12..15
    bf(a, c, w4); bf(b, d, w4);
    bf(a, b, w8); bf(c, d, w8b);
    rowSt(re, im, a); rowSt(re + 4, im + 4, c); rowSt(re + 8, im + 8, b); rowSt(re + 12, im + 12, d);
}

// the columns c .. c + 3 of the input's 8 rows to 8 values each at o, o + n / 2, o + n / 4, o + 3 n / 4 of the output
static inline __attribute__((always_inline)) void firstCols(const float* sr, const float* si, float* dr, float* di, size_t n, size_t c, size_t o, const Twd& w2, const Twd& w4) {
    const size_t e = n / 8, q = n / 4;
    sr += c; si += c; dr += o; di += o;
    Row x0 = rowLd(sr, si), x1 = rowLd(sr + 4 * e, si + 4 * e), x2 = rowLd(sr + 2 * e, si + 2 * e), x3 = rowLd(sr + 6 * e, si + 6 * e);
    Row x4 = rowLd(sr + e, si + e), x5 = rowLd(sr + 5 * e, si + 5 * e), x6 = rowLd(sr + 3 * e, si + 3 * e), x7 = rowLd(sr + 7 * e, si + 7 * e);
    sumDiff(x0, x1, x1.r, x1.i); sumDiff(x2, x3, x3.r, x3.i); sumDiff(x4, x5, x5.r, x5.i); sumDiff(x6, x7, x7.r, x7.i);
    bfLane<0>(x0, x2, w2); bfLane<1>(x1, x3, w2); bfLane<0>(x4, x6, w2); bfLane<1>(x5, x7, w2);
    bfLane<0>(x0, x4, w4); bfLane<1>(x1, x5, w4); bfLane<2>(x2, x6, w4); bfLane<3>(x3, x7, w4);
    turn(x0.r, x1.r, x2.r, x3.r); turn(x0.i, x1.i, x2.i, x3.i); turn(x4.r, x5.r, x6.r, x7.r); turn(x4.i, x5.i, x6.i, x7.i);
    rowSt(dr, di, x0); rowSt(dr + 4, di + 4, x4);
    rowSt(dr + 2 * q, di + 2 * q, x1); rowSt(dr + 2 * q + 4, di + 2 * q + 4, x5);
    rowSt(dr + q, di + q, x2); rowSt(dr + q + 4, di + q + 4, x6);
    rowSt(dr + 3 * q, di + 3 * q, x3); rowSt(dr + 3 * q + 4, di + 3 * q + 4, x7);
}
static void firstPassA64(const float* sr, const float* si, float* dr, float* di, const Plan& pl, int log2n) {
    const size_t n = (size_t)pl.n;
    const float *wr = pl.wr.data(), *wi = pl.wi.data();
    const Twd w2 = twLd(wr + 1, wi + 1), w4 = twLd(wr + 3, wi + 3);
    const uint32_t* rv = pl.rev.data();
    if (log2n < 10) {
        for (size_t c = 0; c < n / 8; c += 4) firstCols(sr, si, dr, di, n, c, (size_t)rv[8 * c] * 8, w2, w4);   // rv[8 c]: c reversed within log2n - 3 bits
        return;
    }
    // columns in tiles of 16 neighbours (a cache line of every row) times the 4 that fill the same lines of the output
    const size_t top = n / 32;
    for (size_t m = 0; m < top; m += 16)
        for (size_t t = 0; t < n / 8; t += top)
            for (size_t c = t + m; c < t + m + 16; c += 4) firstCols(sr, si, dr, di, n, c, (size_t)rv[8 * c] * 8, w2, w4);
}

// Three stages from half-length h on for the columns j .. j + 3 of one group: 8 rows, ss apart in the source and ds apart in the destination; p, q: the
// twiddles of these columns, the tables of the stages h, 2h and 4h (one, two and four rows) h apart
static inline __attribute__((always_inline)) void cols3(const float* a, const float* b, size_t ss, float* u, float* v, size_t ds, const float* p, const float* q, size_t h) {
    Row x0 = rowLd(a, b), x1 = rowLd(a + ss, b + ss), x2 = rowLd(a + 2 * ss, b + 2 * ss), x3 = rowLd(a + 3 * ss, b + 3 * ss);
    Row x4 = rowLd(a + 4 * ss, b + 4 * ss), x5 = rowLd(a + 5 * ss, b + 5 * ss), x6 = rowLd(a + 6 * ss, b + 6 * ss), x7 = rowLd(a + 7 * ss, b + 7 * ss);
    { const Twd w = twLd(p, q); bf(x0, x1, w); bf(x2, x3, w); bf(x4, x5, w); bf(x6, x7, w); }
    { const Twd w = twLd(p + h, q + h); bf(x0, x2, w); bf(x4, x6, w); }
    { const Twd w = twLd(p + 2 * h, q + 2 * h); bf(x1, x3, w); bf(x5, x7, w); }
    bf(x0, x4, twLd(p + 3 * h, q + 3 * h)); bf(x1, x5, twLd(p + 4 * h, q + 4 * h));
    bf(x2, x6, twLd(p + 5 * h, q + 5 * h)); bf(x3, x7, twLd(p + 6 * h, q + 6 * h));
    rowSt(u, v, x0); rowSt(u + ds, v + ds, x1); rowSt(u + 2 * ds, v + 2 * ds, x2); rowSt(u + 3 * ds, v + 3 * ds, x3);
    rowSt(u + 4 * ds, v + 4 * ds, x4); rowSt(u + 5 * ds, v + 5 * ds, x5); rowSt(u + 6 * ds, v + 6 * ds, x6); rowSt(u + 7 * ds, v + 7 * ds, x7);
}
// Passes from s to d (the same arrays, or arrays that do not overlap)
static void pass3A64(const float* sr, const float* si, float* dr, float* di, size_t n, size_t h, const float* wr, const float* wi) {
    for (size_t i = 0; i < n; i += 8 * h)
        for (size_t j = 0; j < h; j += 4) cols3(sr + i + j, si + i + j, h, dr + i + j, di + i + j, h, wr + h - 1 + j, wi + h - 1 + j, h);
}
// The same in place for long rows. Rows a large power of two apart fall into the same few sets of the first-level cache and push each other out before
// a line is used up, so a few lines of every row go through a buffer, one row after the other.
static void pass3BufA64(float* re, float* im, size_t n, size_t h, const float* wr, const float* wi) {
    constexpr size_t W = 32;
    alignas(64) float br[8 * W], bi[8 * W];
    for (size_t i = 0; i < n; i += 8 * h)
        for (size_t j = 0; j < h; j += W) {
            float *x = re + i + j, *y = im + i + j;
            for (size_t m = 0; m < 8; m++) std::memcpy(br + m * W, x + m * h, sizeof(float) * W);
            for (size_t m = 0; m < 8; m++) std::memcpy(bi + m * W, y + m * h, sizeof(float) * W);
            for (size_t k = 0; k < W; k += 4) cols3(br + k, bi + k, W, br + k, bi + k, W, wr + h - 1 + j + k, wi + h - 1 + j + k, h);
            for (size_t m = 0; m < 8; m++) std::memcpy(x + m * h, br + m * W, sizeof(float) * W);
            for (size_t m = 0; m < 8; m++) std::memcpy(y + m * h, bi + m * W, sizeof(float) * W);
        }
}
static void pass2A64(const float* sr, const float* si, float* dr, float* di, size_t n, size_t h, const float* wr, const float* wi) {
    for (size_t i = 0; i < n; i += 4 * h, sr += 4 * h, si += 4 * h, dr += 4 * h, di += 4 * h)
        for (size_t j = 0; j < h; j += 4) {
            const float *a = sr + j, *b = si + j, *p = wr + h - 1 + j, *q = wi + h - 1 + j;
            Row x0 = rowLd(a, b), x1 = rowLd(a + h, b + h), x2 = rowLd(a + 2 * h, b + 2 * h), x3 = rowLd(a + 3 * h, b + 3 * h);
            { const Twd w = twLd(p, q); bf(x0, x1, w); bf(x2, x3, w); }
            bf(x0, x2, twLd(p + h, q + h)); bf(x1, x3, twLd(p + 2 * h, q + 2 * h));
            float *u = dr + j, *v = di + j;
            rowSt(u, v, x0); rowSt(u + h, v + h, x1); rowSt(u + 2 * h, v + 2 * h, x2); rowSt(u + 3 * h, v + 3 * h, x3);
        }
}
static void forwardA64(float* re, float* im, int log2n) {   // log2n >= 2
    const Plan& pl = planFor(log2n);
    const float *wr = pl.wr.data(), *wi = pl.wi.data();
    if (log2n == 2) { fft4A64(re, im, wr, wi); return; }
    if (log2n == 3) { fft8A64(re, im, wr, wi); return; }
    if (log2n == 4) { fft16A64(re, im, wr, wi); return; }
    const size_t n = (size_t)pl.n;
    thread_local std::vector<float> scratch;
    constexpr size_t PAD = 1040;   // the two halves of the scratch must not fall into the same sets of the cache
    if (scratch.size() < 2 * n + PAD) scratch.resize(2 * n + PAD);
    float *cr = scratch.data(), *ci = cr + n + PAD;
    firstPassA64(re, im, cr, ci, pl, log2n);
    // blocks of 2^5 .. 2^12 values up to their own length, then three stages per pass over the whole. After the first pass a block has two to nine
    // stages left: passes of three, and of two where three would leave one
    int lb = log2n;
    while (lb > 12) lb -= 3;
    const size_t B = (size_t)1 << lb;
    for (size_t o = 0; o < n; o += B) {
        const float *sr = cr + o, *si = ci + o;
        size_t h = 8;
        for (int left = lb - 3; left > 0;) {
            const int s = left == 2 || left == 4 ? 2 : 3;
            if (s == 3) pass3A64(sr, si, re + o, im + o, B, h, wr, wi); else pass2A64(sr, si, re + o, im + o, B, h, wr, wi);
            sr = re + o; si = im + o; h <<= s; left -= s;
        }
    }
    for (size_t h = B; h < n; h *= 8) pass3BufA64(re, im, n, h, wr, wi);
}
#endif

DECT2_SIMD_BODY void forwardBody(float* __restrict re, float* __restrict im, int log2n, int passFrom) {
    const Plan& pl = planFor(log2n);
    const int n = pl.n;
    // bit reversal as a gather from a copy (re[i] = old re[rev[i]], what the swaps of the involution give) with the first stage (half = 1,
    // no multiplications) in the same pass: the swap loop's branch (j > i) was mispredicted half the time and cost more than all the
    // butterflies
    thread_local std::vector<float> scratch;
    if (scratch.size() < 2 * (size_t)n) scratch.resize(2 * (size_t)n);
    float* __restrict cr = scratch.data();
    float* __restrict ci = cr + n;
    std::memcpy(cr, re, sizeof(float) * n);
    std::memcpy(ci, im, sizeof(float) * n);
    auto first = [&](uint32_t i, uint32_t a, uint32_t b) {
        const float ar = cr[a], ai = ci[a], br = cr[b], bi = ci[b];
        re[i] = ar + br; im[i] = ai + bi; re[i + 1] = ar - br; im[i + 1] = ai - bi;
    };
    if (log2n >= 8) {
        // in 16 x 16 tiles: i = (hi, mid, lo) reads (rev lo, rev mid, rev hi), so both the reads and the writes of a tile stay within
        // 16 cache-line runs instead of jumping across the whole array for every sample
        constexpr int B = 4;
        static constexpr uint8_t r4[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};
        const int mb = log2n - 2 * B, sh = mb + B;
        const uint32_t* rv = pl.rev.data();
        for (uint32_t mid = 0; mid < (1u << mb); mid++) {
            const uint32_t rmid = rv[mid << B] >> B & ((1u << mb) - 1);   // mid's bits reversed within mb bits
            for (uint32_t hi = 0; hi < 16; hi++) {
                const uint32_t i0 = hi << sh | mid << B, s0 = rmid << B | r4[hi];
                for (uint32_t lo = 0; lo < 16; lo += 2) first(i0 | lo, (uint32_t)r4[lo] << sh | s0, (uint32_t)r4[lo + 1] << sh | s0);
            }
        }
    } else {
        const uint32_t* __restrict rv = pl.rev.data();
        for (int i = 0; i < n; i += 2) first((uint32_t)i, rv[i], rv[i + 1]);
    }
    // the stages below half-length passFrom one by one, as before; the callers run the rest several stages per pass
    for (int h = 2; h < n && h < passFrom; h <<= 1) {
        const float* __restrict wr = &pl.wr[h - 1];
        const float* __restrict wi = &pl.wi[h - 1];
        for (int i = 0; i < n; i += 2 * h) {
            float* __restrict ar = re + i;
            float* __restrict ai = im + i;
            float* __restrict br = re + i + h;
            float* __restrict bi = im + i + h;
            for (int j = 0; j < h; j++) {
                const float tr = wr[j] * br[j] - wi[j] * bi[j];
                const float ti = wr[j] * bi[j] + wi[j] * br[j];
                br[j] = ar[j] - tr; bi[j] = ai[j] - ti;
                ar[j] += tr; ai[j] += ti;
            }
        }
    }
}

#if defined(DECT2_X86_DISPATCH)
// AVX2: eight j at a time from half-length 8 on, the stages 2 and 4 with four. In every butterfly the first product of each sum is fused and the second
// rounded, whatever the compiler (written out here: GCC and clang contract a plain loop differently), so all x86 builds give the same bits;
// tests/dsp/test_fft_bits.cpp compares them with the same butterflies one at a time and measures the rounding error.
DECT2_AVX2_TARGET static inline void bfly8(__m256& ar, __m256& ai, __m256& br, __m256& bi, const float* wrp, const float* wip) {
    const __m256 wr = _mm256_loadu_ps(wrp), wi = _mm256_loadu_ps(wip);
    const __m256 tr = _mm256_fmsub_ps(wr, br, _mm256_mul_ps(wi, bi));
    const __m256 ti = _mm256_fmadd_ps(wr, bi, _mm256_mul_ps(wi, br));
    br = _mm256_sub_ps(ar, tr); bi = _mm256_sub_ps(ai, ti);
    ar = _mm256_add_ps(ar, tr); ai = _mm256_add_ps(ai, ti);
}
DECT2_AVX2_TARGET static inline void bfly4(__m128& ar, __m128& ai, __m128& br, __m128& bi, __m128 wr, __m128 wi) {
    const __m128 tr = _mm_fmsub_ps(wr, br, _mm_mul_ps(wi, bi));
    const __m128 ti = _mm_fmadd_ps(wr, bi, _mm_mul_ps(wi, br));
    br = _mm_sub_ps(ar, tr); bi = _mm_sub_ps(ai, ti);
    ar = _mm_add_ps(ar, tr); ai = _mm_add_ps(ai, ti);
}
DECT2_AVX2_TARGET static void stages24Avx2(float* __restrict re, float* __restrict im, int n, const float* wr, const float* wi) {
    const __m128 w2r = _mm_setr_ps(wr[1], wr[2], wr[1], wr[2]), w2i = _mm_setr_ps(wi[1], wi[2], wi[1], wi[2]);
    const __m128 w4r = _mm_loadu_ps(wr + 3), w4i = _mm_loadu_ps(wi + 3);
    if (n == 4) {
        __m128 r = _mm_loadu_ps(re), i = _mm_loadu_ps(im);
        __m128 ar = _mm_movelh_ps(r, r), ai = _mm_movelh_ps(i, i), br = _mm_movehl_ps(r, r), bi = _mm_movehl_ps(i, i);
        bfly4(ar, ai, br, bi, w2r, w2i);
        _mm_storeu_ps(re, _mm_movelh_ps(ar, br)); _mm_storeu_ps(im, _mm_movelh_ps(ai, bi));
        return;
    }
    for (int i = 0; i < n; i += 8) {
        const __m128 r0 = _mm_loadu_ps(re + i), r1 = _mm_loadu_ps(re + i + 4), i0 = _mm_loadu_ps(im + i), i1 = _mm_loadu_ps(im + i + 4);
        __m128 ar = _mm_movelh_ps(r0, r1), br = _mm_movehl_ps(r1, r0), ai = _mm_movelh_ps(i0, i1), bi = _mm_movehl_ps(i1, i0);
        bfly4(ar, ai, br, bi, w2r, w2i);
        __m128 cr = _mm_movelh_ps(ar, br), ci = _mm_movelh_ps(ai, bi), dr = _mm_movehl_ps(br, ar), di = _mm_movehl_ps(bi, ai);
        bfly4(cr, ci, dr, di, w4r, w4i);
        _mm_storeu_ps(re + i, cr); _mm_storeu_ps(re + i + 4, dr); _mm_storeu_ps(im + i, ci); _mm_storeu_ps(im + i + 4, di);
    }
}
#define DECT2_LD(m) __m256 r##m = _mm256_loadu_ps(x + (m) * (size_t)h), i##m = _mm256_loadu_ps(y + (m) * (size_t)h)
#define DECT2_ST(m) _mm256_storeu_ps(x + (m) * (size_t)h, r##m); _mm256_storeu_ps(y + (m) * (size_t)h, i##m)
#define DECT2_BF(a, b, k) bfly8(r##a, i##a, r##b, i##b, wr + (k), wi + (k))
DECT2_AVX2_TARGET static void pass8Avx2(float* __restrict re, float* __restrict im, int n, int h, const float* wr, const float* wi) {
    for (int i = 0; i < n; i += 8 * h)
        for (int j = 0; j < h; j += 8) {
            float *x = re + i + j, *y = im + i + j;
            const int k1 = h - 1 + j, k2 = 2 * h - 1 + j, k4 = 4 * h - 1 + j;
            DECT2_LD(0); DECT2_LD(1); DECT2_LD(2); DECT2_LD(3); DECT2_LD(4); DECT2_LD(5); DECT2_LD(6); DECT2_LD(7);
            DECT2_BF(0, 1, k1); DECT2_BF(2, 3, k1); DECT2_BF(4, 5, k1); DECT2_BF(6, 7, k1);
            DECT2_BF(0, 2, k2); DECT2_BF(1, 3, k2 + h); DECT2_BF(4, 6, k2); DECT2_BF(5, 7, k2 + h);
            DECT2_BF(0, 4, k4); DECT2_BF(1, 5, k4 + h); DECT2_BF(2, 6, k4 + 2 * h); DECT2_BF(3, 7, k4 + 3 * h);
            DECT2_ST(0); DECT2_ST(1); DECT2_ST(2); DECT2_ST(3); DECT2_ST(4); DECT2_ST(5); DECT2_ST(6); DECT2_ST(7);
        }
}
DECT2_AVX2_TARGET static void pass4Avx2(float* __restrict re, float* __restrict im, int n, int h, const float* wr, const float* wi) {
    for (int i = 0; i < n; i += 4 * h)
        for (int j = 0; j < h; j += 8) {
            float *x = re + i + j, *y = im + i + j;
            DECT2_LD(0); DECT2_LD(1); DECT2_LD(2); DECT2_LD(3);
            DECT2_BF(0, 1, h - 1 + j); DECT2_BF(2, 3, h - 1 + j);
            DECT2_BF(0, 2, 2 * h - 1 + j); DECT2_BF(1, 3, 3 * h - 1 + j);
            DECT2_ST(0); DECT2_ST(1); DECT2_ST(2); DECT2_ST(3);
        }
}
DECT2_AVX2_TARGET static void pass2Avx2(float* __restrict re, float* __restrict im, int n, int h, const float* wr, const float* wi) {
    for (int i = 0; i < n; i += 2 * h)
        for (int j = 0; j < h; j += 8) {
            float *x = re + i + j, *y = im + i + j;
            DECT2_LD(0); DECT2_LD(1);
            DECT2_BF(0, 1, h - 1 + j);
            DECT2_ST(0); DECT2_ST(1);
        }
}
#undef DECT2_LD
#undef DECT2_ST
#undef DECT2_BF
DECT2_AVX2_TARGET static void stagesAvx2(float* __restrict re, float* __restrict im, int n, int h, const float* wr, const float* wi) {
    while (h < n) {
        if (8 * h <= n) { pass8Avx2(re, im, n, h, wr, wi); h *= 8; }
        else if (4 * h <= n) { pass4Avx2(re, im, n, h, wr, wi); h *= 4; }
        else { pass2Avx2(re, im, n, h, wr, wi); h *= 2; }
    }
}
DECT2_AVX2_TARGET static void forwardAvx2(float* __restrict re, float* __restrict im, int log2n) {
    forwardBody(re, im, log2n, 2);   // the bit reversal and the first stage
    const Plan& pl = planFor(log2n);
    const int n = pl.n, B = fftBlock(n);
    if (n < 4) return;
    const float *wr = pl.wr.data(), *wi = pl.wi.data();
    for (int o = 0; o < n; o += B) {
        stages24Avx2(re + o, im + o, B, wr, wi);
        stagesAvx2(re + o, im + o, B, 8, wr, wi);
    }
    stagesAvx2(re, im, n, B < 8 ? 8 : B, wr, wi);
}
#endif

void forward(float* __restrict re, float* __restrict im, int log2n) {
#if defined(DECT2_FFT_A64)
    if (log2n >= 2) { forwardA64(re, im, log2n); return; }
#endif
#if defined(DECT2_X86_DISPATCH)
    if (cpuHasAvx2()) { forwardAvx2(re, im, log2n); return; }
#endif
#if !DECT2_FFT_NEON && !defined(__clang__) && (defined(__FMA__) || defined(__ARM_FEATURE_FMA))
    // GCC with fused multiply-add in the baseline (an AVX2 build, or a non-NEON FMA target): its contraction of the one-stage loop is not
    // reproduced by the plain passes (seen with GCC on arm64), so the loop stays for every stage
    forwardBody(re, im, log2n, 1 << 30);
    return;
#endif
    forwardBody(re, im, log2n, 4);
    const Plan& pl = planFor(log2n);
    const int n = pl.n;
    if (n <= 4) return;
#if DECT2_FFT_NEON
    const int B = fftBlock(n);
    for (int o = 0; o < n; o += B) fftStagesNeon(re + o, im + o, B, 4, pl.wr.data(), pl.wi.data());
    fftStagesNeon(re, im, n, B, pl.wr.data(), pl.wi.data());
#else
    // the baseline x86 copy and other targets: no fused multiply-add (or clang, checked), so the passes give the loop's bits
    const float* wr = pl.wr.data();
    const float* wi = pl.wi.data();
    auto stages = [&](float* r, float* i, int m, int h) {
        while (h < m) {
            if (8 * h <= m) { stagesPassGeneric<3>(r, i, m, h, wr, wi); h *= 8; }
            else if (4 * h <= m) { stagesPassGeneric<2>(r, i, m, h, wr, wi); h *= 4; }
            else { stagesPassGeneric<1>(r, i, m, h, wr, wi); h *= 2; }
        }
    };
    const int B = fftBlock(n);
    for (int o = 0; o < n; o += B) stages(re + o, im + o, B, 4);
    stages(re, im, n, B);
#endif
}
} // namespace

void fftSplit(float* re, float* im, int log2n, bool inverse) {
    if (log2n < 1) return;
    if (inverse) forward(im, re, log2n);   // ifft(x) = swap(fft(swap(x))): the unnormalised inverse
    else forward(re, im, log2n);
}

// c[i strideC] = sum_k f[k] a[i step + k] for i < n, k < p. Eight partial sums an output, added in a fixed order, the last p mod 8 products one by one
// behind them. Four outputs side by side: alone, each addition waited for the one before it. The values do not depend on that.
DECT2_SIMD_BODY void filterBody(const float* a, int step, const float* f, float* c, int strideC, int n, int p) {
    const int p8 = p & ~7;
    const auto fold = [](const Vec8f& v) { return ((v[0] + v[4]) + (v[1] + v[5])) + ((v[2] + v[6]) + (v[3] + v[7])); };
    int i = 0;
    for (; i + 4 <= n; i += 4) {
        const float* x0 = a + (size_t)i * step; const float* x1 = x0 + step; const float* x2 = x1 + step; const float* x3 = x2 + step;
        Vec8f s0 = {}, s1 = {}, s2 = {}, s3 = {};
        for (int k = 0; k < p8; k += 8) {
            Vec8f h, u0, u1, u2, u3;
            DECT2_VEC_LOAD(h, f + k);
            DECT2_VEC_LOAD(u0, x0 + k); DECT2_VEC_LOAD(u1, x1 + k); DECT2_VEC_LOAD(u2, x2 + k); DECT2_VEC_LOAD(u3, x3 + k);
            s0 += h * u0; s1 += h * u1; s2 += h * u2; s3 += h * u3;
        }
        float r0 = fold(s0), r1 = fold(s1), r2 = fold(s2), r3 = fold(s3);
        for (int k = p8; k < p; k++) { r0 += f[k] * x0[k]; r1 += f[k] * x1[k]; r2 += f[k] * x2[k]; r3 += f[k] * x3[k]; }
        float* o = c + (size_t)i * strideC;
        o[0] = r0; o[strideC] = r1; o[2 * (size_t)strideC] = r2; o[3 * (size_t)strideC] = r3;
    }
    for (; i < n; i++) {
        const float* x = a + (size_t)i * step;
        Vec8f s = {};
        for (int k = 0; k < p8; k += 8) { Vec8f h, u; DECT2_VEC_LOAD(h, f + k); DECT2_VEC_LOAD(u, x + k); s += h * u; }
        float r = fold(s);
        for (int k = p8; k < p; k++) r += f[k] * x[k];
        c[(size_t)i * strideC] = r;
    }
}

DECT2_SIMD_BODY void convCorrBody(const float* a, const float* f, float* c, int strideC, int n, int p) {
    if (p <= 32) { convCorrShortBody(a, f, c, strideC, n, p); return; }
    filterBody(a, 1, f, c, strideC, n, p);
}
DECT2_AVX2_DISPATCH(void, convCorr, (const float* a, const float* f, float* c, int strideC, int n, int p), (a, f, c, strideC, n, p))

DECT2_SIMD_BODY void desampBody(const float* a, int decim, const float* f, float* c, int n, int p) { filterBody(a, decim, f, c, 1, n, p); }
DECT2_AVX2_DISPATCH(void, desamp, (const float* a, int decim, const float* f, float* c, int n, int p), (a, decim, f, c, n, p))

void hannWindowNorm(float* w, int n) {
    const double scale = std::sqrt(8.0 / 3.0);
    for (int i = 0; i < n; i++) w[i] = (float)(scale * 0.5 * (1.0 - std::cos(2.0 * M_PI * i / n)));
}

DECT2_SIMD_BODY void syrkLowerTBody(const float* x, int rows, int n, float* a) {
    std::memset(a, 0, sizeof(float) * (size_t)n * n);
    for (int r = 0; r < rows; r++) {
        const float* __restrict xr = x + (size_t)r * n;
        for (int i = 0; i < n; i++) {
            float* __restrict row = a + (size_t)i * n;
            const float xi = xr[i];
            for (int j = 0; j <= i; j++) row[j] += xi * xr[j];   // an axpy per row: vectorises
        }
    }
}
#if defined(DECT2_X86_DISPATCH)
// AVX2 + FMA: the same sums in tiles of 4 x 16 elements of a held in registers over blocks of 256 rows (copied to a padded buffer that stays in
// the cache). Every element still adds the rows in order with one fused multiply-add each, which is what the axpy loop above compiles to in its
// AVX2 copy, so the result is the same; the axpy loop is bound by the loads and stores of a (one of each per multiply-add).
DECT2_AVX2_TARGET static void syrkLowerTAvx2(const float* x, int rows, int n, float* a) {
    std::memset(a, 0, sizeof(float) * (size_t)n * n);
    constexpr int RB = 256;
    const int np = (n + 3 + 15) & ~15;   // row length of the copy: room for the tiles past the last column and row
    thread_local std::vector<float> buf;
    for (int r0 = 0; r0 < rows; r0 += RB) {
        const int nr = std::min(RB, rows - r0);
        buf.assign((size_t)nr * np, 0.f);
        for (int r = 0; r < nr; r++) std::memcpy(&buf[(size_t)r * np], x + (size_t)(r0 + r) * n, sizeof(float) * (size_t)n);
        const float* bp = buf.data();
        for (int i0 = 0; i0 < n; i0 += 4)
            for (int j0 = 0; j0 <= i0 + 3 && j0 < n; j0 += 16) {
                alignas(32) float t[4][16];
                for (int q = 0; q < 4; q++)
                    for (int c = 0; c < 16; c++) {
                        const int i = i0 + q, j = j0 + c;
                        t[q][c] = (i < n && j <= i) ? a[(size_t)i * n + j] : 0.f;
                    }
                __m256 c00 = _mm256_load_ps(&t[0][0]), c01 = _mm256_load_ps(&t[0][8]), c10 = _mm256_load_ps(&t[1][0]), c11 = _mm256_load_ps(&t[1][8]);
                __m256 c20 = _mm256_load_ps(&t[2][0]), c21 = _mm256_load_ps(&t[2][8]), c30 = _mm256_load_ps(&t[3][0]), c31 = _mm256_load_ps(&t[3][8]);
                for (int r = 0; r < nr; r++) {
                    const float* xr = bp + (size_t)r * np;
                    const __m256 x0 = _mm256_loadu_ps(xr + j0), x1 = _mm256_loadu_ps(xr + j0 + 8);
                    const __m256 y0 = _mm256_broadcast_ss(xr + i0), y1 = _mm256_broadcast_ss(xr + i0 + 1);
                    const __m256 y2 = _mm256_broadcast_ss(xr + i0 + 2), y3 = _mm256_broadcast_ss(xr + i0 + 3);
                    c00 = _mm256_fmadd_ps(y0, x0, c00); c01 = _mm256_fmadd_ps(y0, x1, c01);
                    c10 = _mm256_fmadd_ps(y1, x0, c10); c11 = _mm256_fmadd_ps(y1, x1, c11);
                    c20 = _mm256_fmadd_ps(y2, x0, c20); c21 = _mm256_fmadd_ps(y2, x1, c21);
                    c30 = _mm256_fmadd_ps(y3, x0, c30); c31 = _mm256_fmadd_ps(y3, x1, c31);
                }
                _mm256_store_ps(&t[0][0], c00); _mm256_store_ps(&t[0][8], c01); _mm256_store_ps(&t[1][0], c10); _mm256_store_ps(&t[1][8], c11);
                _mm256_store_ps(&t[2][0], c20); _mm256_store_ps(&t[2][8], c21); _mm256_store_ps(&t[3][0], c30); _mm256_store_ps(&t[3][8], c31);
                for (int q = 0; q < 4; q++)
                    for (int c = 0; c < 16; c++) {
                        const int i = i0 + q, j = j0 + c;
                        if (i < n && j <= i) a[(size_t)i * n + j] = t[q][c];
                    }
            }
    }
}
void syrkLowerT(const float* x, int rows, int n, float* a) {
    if (cpuHasAvx2()) { syrkLowerTAvx2(x, rows, n, a); return; }
    syrkLowerTBody(x, rows, n, a);
}
#else
DECT2_AVX2_DISPATCH(void, syrkLowerT, (const float* x, int rows, int n, float* a), (x, rows, n, a))
#endif

DECT2_SIMD_BODY void gemvTBody(const float* x, int rows, int n, const float* t, float* b) {
    std::memset(b, 0, sizeof(float) * n);
    for (int r = 0; r < rows; r++) {
        const float* __restrict xr = x + (size_t)r * n;
        const float tr = t[r];
        for (int i = 0; i < n; i++) b[i] += tr * xr[i];
    }
}
DECT2_AVX2_DISPATCH(void, gemvT, (const float* x, int rows, int n, const float* t, float* b), (x, rows, n, t, b))

#endif

} // namespace dect2
