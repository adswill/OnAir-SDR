// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/thread_name.h"
#include "dect2/atsc/atsc_rx.h"
#include "dect2/atsc/atsc.h"
#include "dect2/atsc/atsc_gen.h"   // rrcValue
#include "dect2/atsc/atsc_mh.h"
#include "atsc_echo.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include "dect2/dsp/dsp_compat.h"
#include "dect2/common/platform.h"
#include "dect2/dsp/simd.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/stage_prof.h"
#if defined(DECT2_X86_DISPATCH)
#include <immintrin.h>
#endif
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>
#endif

namespace dect2 {
namespace atsc {

// stage A filter for outputs k0..k1, safe to split across threads
// Shared-window layout of the taps (PfbPad): every phase's row holds `shift` zeros, the 2J taps, then zeros up to its length L, so that output u
// of a group of four whose window starts s_u samples after the group's first (0 <= s_u <= shift) reads W taps from offset shift - s_u.
struct PfbPad { const float* t = nullptr; int L = 0, W = 0, shift = 0; size_t avail = 0; };
#if defined(DECT2_X86_DISPATCH)
// x86, AVX2 + FMA: the shared-window filter below eight lanes wide (one data vector per eight taps of all four outputs), the four results summed
// across lanes together with two rounds of hadd. Returns where it stopped (the last few outputs of the block go the usual way).
DECT2_AVX2_TARGET static size_t pfbPadAvx2(int J, int NPH, const float* re, const float* im, int64_t base, double pos0, double step, size_t k,
                                           size_t k1, float* outRe, float* outIm, const PfbPad& pad) {
    const int W = pad.W, L = pad.L;
    // the four positions side by side: pos = pos0 + (k + u) step, its floor relative to the buffer (exact in double, small enough for int32),
    // the nearest of the NPH phases, and the step to the next sample when that phase is NPH
    const __m256d vpos0 = _mm256_set1_pd(pos0), vstep = _mm256_set1_pd(step), voff = _mm256_set_pd(3, 2, 1, 0);
    const __m256d vbase = _mm256_set1_pd((double)base), vnph = _mm256_set1_pd((double)NPH), vhalf = _mm256_set1_pd(0.5);
    const __m128i lastPh = _mm_set1_epi32(NPH - 1);
    for (; k + 4 <= k1; k += 4) {
        const __m256d pos = _mm256_add_pd(vpos0, _mm256_mul_pd(_mm256_add_pd(_mm256_set1_pd((double)k), voff), vstep));
        const __m256d fl = _mm256_floor_pd(pos);
        __m128i ph = _mm256_cvttpd_epi32(_mm256_add_pd(_mm256_mul_pd(_mm256_sub_pd(pos, fl), vnph), vhalf));
        __m128i rel = _mm256_cvttpd_epi32(_mm256_sub_pd(fl, vbase));
        const __m128i wrap = _mm_cmpgt_epi32(ph, lastPh);   // -1 where the phase rounded up to NPH: phase 0 of the next sample
        ph = _mm_andnot_si128(wrap, ph);
        rel = _mm_sub_epi32(rel, wrap);
        alignas(16) int32_t ri[4], phi[4];
        _mm_store_si128((__m128i*)ri, rel);
        _mm_store_si128((__m128i*)phi, ph);
        const int64_t b = (int64_t)ri[0] - J + 1;
        bool fits = b >= 0 && (size_t)(b + W) <= pad.avail;
        const float* tp[4];
        for (int u = 0; u < 4; u++) {
            const int sh = ri[u] - ri[0];
            fits = fits && sh >= 0 && sh <= pad.shift;
            tp[u] = pad.t + (size_t)phi[u] * L + (pad.shift - std::min(std::max(sh, 0), pad.shift));
        }
        if (!fits) break;
        const float* pr = re + b;
        const float* pi_ = im + b;
        __m256 ar[4], ai[4];
        for (int u = 0; u < 4; u++) ar[u] = ai[u] = _mm256_setzero_ps();
        for (int j = 0; j < W; j += 8) {
            const __m256 r = _mm256_loadu_ps(pr + j), m = _mm256_loadu_ps(pi_ + j);
            for (int u = 0; u < 4; u++) {
                const __m256 t = _mm256_loadu_ps(tp[u] + j);
                ar[u] = _mm256_fmadd_ps(r, t, ar[u]);
                ai[u] = _mm256_fmadd_ps(m, t, ai[u]);
            }
        }
        // hadd(hadd(s0, s1), hadd(s2, s3)) holds, in each 128-bit half, the four outputs' sums of that half
        const __m256 hr = _mm256_hadd_ps(_mm256_hadd_ps(ar[0], ar[1]), _mm256_hadd_ps(ar[2], ar[3]));
        const __m256 hi = _mm256_hadd_ps(_mm256_hadd_ps(ai[0], ai[1]), _mm256_hadd_ps(ai[2], ai[3]));
        _mm_storeu_ps(outRe + k, _mm_add_ps(_mm256_castps256_ps128(hr), _mm256_extractf128_ps(hr, 1)));
        _mm_storeu_ps(outIm + k, _mm_add_ps(_mm256_castps256_ps128(hi), _mm256_extractf128_ps(hi, 1)));
    }
    return k;
}
#endif
DECT2_SIMD_BODY void pfbBlockBody(const float* taps, int J, int NPH, const float* re, const float* im, int64_t base,
                                 double pos0, double step, size_t k0, size_t k1, float* outRe, float* outIm, PfbPad pad) {
    const int T = 2 * J;
    size_t k = k0;
#if defined(__GNUC__) && !defined(DECT2_NO_SIMD)
    // Four outputs that share one window of input samples: the four start within a few samples of each other (the output step is one symbol, 0.74
    // input samples at 8 Msps), so with the taps of each placed at its offset in a zero-padded row (pad) the data are loaded once for all four, and
    // each tap vector feeds two multiply-adds: half the loads of one window per output (that loop is load-bound: three loads per two multiply-adds)
    // for a few more multiply-adds (W = 2J + shift rounded up to 8). Two partial sums per row and output: sixteen independent chains.
#if defined(DECT2_X86_DISPATCH)
    if (pad.t && cpuHasAvx2()) k = pfbPadAvx2(J, NPH, re, im, base, pos0, step, k, k1, outRe, outIm, pad);
#endif
    if (pad.t) {
        typedef float v4 __attribute__((vector_size(16)));
        auto ld = [](const float* p) { v4 v; std::memcpy(&v, p, 16); return v; };
        const int W = pad.W, L = pad.L;
        for (; k + 4 <= k1; k += 4) {
            int64_t i0[4]; int phi[4];
            for (int u = 0; u < 4; u++) {
                const double pos = pos0 + (double)(k + (size_t)u) * step;
                i0[u] = ifloor(pos);
                phi[u] = (int)((pos - (double)i0[u]) * NPH + 0.5);
                if (phi[u] >= NPH) { phi[u] = 0; i0[u]++; }
            }
            const int64_t b = i0[0] - base - J + 1;
            bool fits = b >= 0 && (size_t)(b + W) <= pad.avail;
            const float* tp[4];
            for (int u = 0; u < 4; u++) {
                const int64_t sh = i0[u] - i0[0];
                fits = fits && sh >= 0 && sh <= pad.shift;
                tp[u] = pad.t + (size_t)phi[u] * L + (pad.shift - (int)std::min<int64_t>(std::max<int64_t>(sh, 0), pad.shift));
            }
            if (!fits) break;   // the rest (the last few outputs of the block) the usual way
            const float* pr = re + b;
            const float* pi_ = im + b;
            // written out: as arrays and a loop over the four outputs, clang keeps the sixteen sums in memory
            v4 ar0 = {}, ar1 = {}, ar2 = {}, ar3 = {}, ai0 = {}, ai1 = {}, ai2 = {}, ai3 = {}, br0 = {}, br1 = {}, br2 = {}, br3 = {}, bi0 = {}, bi1 = {}, bi2 = {}, bi3 = {};
            const float *t0 = tp[0], *t1 = tp[1], *t2 = tp[2], *t3 = tp[3];
            for (int j = 0; j < W; j += 8) {
                const v4 r0 = ld(pr + j), m0 = ld(pi_ + j), r1 = ld(pr + j + 4), m1 = ld(pi_ + j + 4);
                v4 t = ld(t0 + j); ar0 += r0 * t; ai0 += m0 * t;
                t = ld(t0 + j + 4); br0 += r1 * t; bi0 += m1 * t;
                t = ld(t1 + j); ar1 += r0 * t; ai1 += m0 * t;
                t = ld(t1 + j + 4); br1 += r1 * t; bi1 += m1 * t;
                t = ld(t2 + j); ar2 += r0 * t; ai2 += m0 * t;
                t = ld(t2 + j + 4); br2 += r1 * t; bi2 += m1 * t;
                t = ld(t3 + j); ar3 += r0 * t; ai3 += m0 * t;
                t = ld(t3 + j + 4); br3 += r1 * t; bi3 += m1 * t;
            }
            auto put = [&](size_t u, v4 sr, v4 si) { outRe[k + u] = (sr[0] + sr[1]) + (sr[2] + sr[3]); outIm[k + u] = (si[0] + si[1]) + (si[2] + si[3]); };
            put(0, ar0 + br0, ai0 + bi0); put(1, ar1 + br1, ai1 + bi1); put(2, ar2 + br2, ai2 + bi2); put(3, ar3 + br3, ai3 + bi3);
        }
    }
#else
    (void)pad;
#endif
    for (; k < k1; k++) {
        const double pos = pos0 + (double)k * step;
        int64_t i0 = ifloor(pos);
        int phi = (int)((pos - (double)i0) * NPH + 0.5);
        if (phi >= NPH) { phi = 0; i0++; }
        const float* tp = &taps[(size_t)phi * T];
        const size_t b0 = (size_t)(i0 - base - J + 1);
        const float* pr = &re[b0];
        const float* pi_ = &im[b0];
        float sr = 0, si = 0;
        int j = 0;
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
        float32x4_t ar = vdupq_n_f32(0), ai = vdupq_n_f32(0), br = ar, bi = ai;   // two partial sums per array: the chain of dependent multiply-adds is the limit
        for (; j + 8 <= T; j += 8) {
            const float32x4_t t4 = vld1q_f32(tp + j), u4 = vld1q_f32(tp + j + 4);
            ar = vfmaq_f32(ar, vld1q_f32(pr + j), t4);
            ai = vfmaq_f32(ai, vld1q_f32(pi_ + j), t4);
            br = vfmaq_f32(br, vld1q_f32(pr + j + 4), u4);
            bi = vfmaq_f32(bi, vld1q_f32(pi_ + j + 4), u4);
        }
        for (; j + 4 <= T; j += 4) {
            const float32x4_t t4 = vld1q_f32(tp + j);
            ar = vfmaq_f32(ar, vld1q_f32(pr + j), t4);
            ai = vfmaq_f32(ai, vld1q_f32(pi_ + j), t4);
        }
        sr = vaddvq_f32(vaddq_f32(ar, br)); si = vaddvq_f32(vaddq_f32(ai, bi));
#elif defined(__GNUC__) && !defined(DECT2_NO_SIMD)
        // arrays didn't vectorise, vector type does
        typedef float v8 __attribute__((vector_size(32)));
        v8 ar = {}, ai = {};
        for (; j + 8 <= T; j += 8) {
            v8 t8, r8, i8;
            std::memcpy(&t8, tp + j, sizeof t8); std::memcpy(&r8, pr + j, sizeof r8); std::memcpy(&i8, pi_ + j, sizeof i8);
            ar += r8 * t8; ai += i8 * t8;
        }
        sr = ((ar[0] + ar[4]) + (ar[1] + ar[5])) + ((ar[2] + ar[6]) + (ar[3] + ar[7]));
        si = ((ai[0] + ai[4]) + (ai[1] + ai[5])) + ((ai[2] + ai[6]) + (ai[3] + ai[7]));
#endif
        for (; j < T; j++) { sr += pr[j] * tp[j]; si += pi_[j] * tp[j]; }
        outRe[k] = sr; outIm[k] = si;
    }
}
DECT2_AVX2_DISPATCH(void, pfbBlock, (const float* taps, int J, int NPH, const float* re, const float* im, int64_t base, double pos0, double step, size_t k0, size_t k1, float* outRe, float* outIm, PfbPad pad), (taps, J, NPH, re, im, base, pos0, step, k0, k1, outRe, outIm, pad))

namespace {
using dect2::math::kPi;
constexpr double kPilotHz = -(3.0e6 - 0.309440559e6);   // pilot relative to the centre of the channel
constexpr int kSegSamples = 2 * kSegSyms;               // 1664 samples at 2 per symbol
constexpr int kNF = 24;                                 // equaliser taps after the cursor (future samples)
constexpr int kNP = 103;                                // taps before the cursor
constexpr int kL = kNF + kNP + 1;                       // 128
// The earliest path (symbols before the strongest) the pre-echo canceller handles: 330 symbols = 30.7 us, the pre-echo range of A/74 Table 5.6
// (-30 us at -7 dB). 3.9 stopped at 100 (9.3 us), so the -10, -15 and -30 us guideline echoes were never cancelled. The canceller's fit needs
// 200 field sync symbols clear of the earlier path, which holds up to about 500.
constexpr int kMaxPre = 330;
// The latest path (symbols after the strongest) the post-echo canceller handles: 480 symbols = 44.6 us (A/74: +40 us at -4 dB in Table 5.6,
// R2.2's path 6 at 39.8 us). The decision feedback taps reach 128 symbols (11.9 us); 3.9 had nothing beyond them.
constexpr int kMaxPost = 480;
constexpr int kPostMin = 118;   // nearer post-echoes are the decision feedback equaliser's
constexpr int kPreTail = kSegSyms;                           // symbols kept after a field (the next field sync segment has completed)

inline cf32 expj(double a) { return cf32((float)std::cos(a), (float)std::sin(a)); }

// cheaper atan2, good enough for the pll
// The nearest of the eight levels: max(-7, min(7, 2 floor(y / 2) + 1)), the same value for every y (NaN gives 7 in both). The halved value is
// clamped first so that the floor is of a small number: on x86 without SSE4.1 that is a truncation, not a call to floorf.
inline float quant8(float y) {
#if defined(DECT2_X86_DISPATCH)
    // x86: 7 - 2 * (the number of the boundaries -3 ... 3 above y / 2), the comparisons side by side in two vectors: one conversion instead of
    // a truncation and two conversions (this sits on the decision feedback's chain from one symbol to the next)
    const __m128 t = _mm_set1_ps(y * 0.5f);
    const __m128i a = _mm_castps_si128(_mm_cmplt_ps(t, _mm_setr_ps(-3.f, -2.f, -1.f, 0.f)));
    const __m128i b = _mm_castps_si128(_mm_cmplt_ps(t, _mm_setr_ps(1.f, 2.f, 3.f, -INFINITY)));   // the last lane never counts
    __m128i c = _mm_add_epi32(a, b);   // per lane 0, -1 or -2
    c = _mm_add_epi32(c, _mm_shuffle_epi32(c, 0x4E));
    c = _mm_add_epi32(c, _mm_shuffle_epi32(c, 0xB1));
    return 7.f + 2.f * (float)_mm_cvtsi128_si32(c);
#else
    return std::max(-7.f, std::min(7.f, 2.f * std::floor(y * 0.5f) + 1.f));
#endif
}

#if defined(DECT2_X86_DISPATCH)
// x86, AVX2 + FMA: the decision feedback pass of equalize() (four decisions into the next B accumulators), eight lanes with fused multiply-adds
DECT2_AVX2_TARGET void dfeAddAvx2(float* __restrict a, const float* __restrict f0, const float* __restrict f1, const float* __restrict f2,
                                  const float* __restrict f3, int B, float d0, float d1, float d2, float d3) {
    const __m256 v0 = _mm256_set1_ps(d0), v1 = _mm256_set1_ps(d1), v2 = _mm256_set1_ps(d2), v3 = _mm256_set1_ps(d3);
    int m = 0;
    for (; m + 8 <= B; m += 8) {
        const __m256 s = _mm256_fmadd_ps(v3, _mm256_loadu_ps(f0 + m), _mm256_mul_ps(v2, _mm256_loadu_ps(f1 + m)));
        const __m256 t = _mm256_fmadd_ps(v1, _mm256_loadu_ps(f2 + m), _mm256_mul_ps(v0, _mm256_loadu_ps(f3 + m)));
        _mm256_storeu_ps(a + m, _mm256_add_ps(_mm256_loadu_ps(a + m), _mm256_add_ps(s, t)));
    }
    for (; m < B; m++) a[m] += (d3 * f0[m] + d2 * f1[m]) + (d1 * f2[m] + d0 * f3[m]);
}
// x86, AVX2 + FMA: the decision feedback equaliser's loop over a field (equalize(), B > 0), the same steps with fused multiply-adds and the
// level decision as one rounding instruction: the chain from one decision to the next is that decision, a multiply-add and the clamps.
DECT2_AVX2_TARGET static inline float quant8Avx2(float y) {
    __m128 t = _mm_mul_ss(_mm_set_ss(y), _mm_set_ss(0.5f));
    t = _mm_floor_ss(t, t);
    t = _mm_max_ss(_mm_min_ss(t, _mm_set_ss(3.f)), _mm_set_ss(-4.f));   // min first: NaN becomes 3 (a level of 7), as in quant8()
    return _mm_cvtss_f32(_mm_fmadd_ss(t, _mm_set_ss(2.f), _mm_set_ss(1.f)));
}
DECT2_AVX2_TARGET static inline float decideAvx2(int i, float y, const float* fsLv, int mseFrom, float* lv, float* hvB, double& mse, int& nm) {
    static const float syncLv[4] = {5, -5, -5, 5};
    float dec;
    const int sp = i % kSegSyms;
    if (i < 728) {
        dec = fsLv[i];
        if (i >= mseFrom) { const double e = y - fsLv[i]; mse += e * e; nm++; }
    } else if (sp < 4) dec = syncLv[sp];
    else dec = quant8Avx2(y);
    lv[i] = y;
    hvB[i] = dec;
    return dec;
}
DECT2_AVX2_TARGET void dfeFieldAvx2(const float* ffo, float bias, float* fbAcc, const float* fbs, const float* fbt, int B, const float* fsLv,
                                    float* lv, float* hvB, double& mse, int& nm) {
    const int mseFrom = std::max(B, 8);
    for (int i = 0; i < kFieldSyms; i += 4) {
        const float* c = fbAcc + i;
        const float b0 = ffo[i] + bias, b1 = ffo[i + 1] + bias, b2 = ffo[i + 2] + bias, b3 = ffo[i + 3] + bias;
        const float d0 = decideAvx2(i, b0 + c[0], fsLv, mseFrom, lv, hvB, mse, nm);
        const float d1 = decideAvx2(i + 1, b1 + c[1] + d0 * fbt[0], fsLv, mseFrom, lv, hvB, mse, nm);
        const float d2 = decideAvx2(i + 2, b2 + c[2] + d0 * fbt[1] + d1 * fbt[0], fsLv, mseFrom, lv, hvB, mse, nm);
        const float d3 = decideAvx2(i + 3, b3 + c[3] + d0 * fbt[2] + d1 * fbt[1] + d2 * fbt[0], fsLv, mseFrom, lv, hvB, mse, nm);
        dfeAddAvx2(fbAcc + i + 4, fbs, fbs + B, fbs + 2 * B, fbs + 3 * B, B, d0, d1, d2, d3);
    }
}
// x86, AVX2: the sum over a field's data symbols (segments 1 .., positions 4 ..) of the squared distance to the nearest level, eight at a time
// (the distances as before, the sum in four double lanes)
DECT2_AVX2_TARGET double dataDistAvx2(const float* lv) {
    __m256d s0 = _mm256_setzero_pd(), s1 = s0;
    const __m256 three = _mm256_set1_ps(3.f), mfour = _mm256_set1_ps(-4.f), half = _mm256_set1_ps(0.5f), two = _mm256_set1_ps(2.f), one = _mm256_set1_ps(1.f);
    double tail = 0;
    for (int sg = 1; sg < kFieldSegs; sg++) {
        const float* p = lv + (size_t)sg * kSegSyms + 4;
        int j = 0;
        for (; j + 8 <= kSegSyms - 4; j += 8) {
            const __m256 v = _mm256_loadu_ps(p + j);
            __m256 r = _mm256_floor_ps(_mm256_mul_ps(v, half));
            r = _mm256_max_ps(_mm256_min_ps(r, three), mfour);
            const __m256 d = _mm256_sub_ps(v, _mm256_fmadd_ps(r, two, one));
            const __m256 d2 = _mm256_mul_ps(d, d);
            s0 = _mm256_add_pd(s0, _mm256_cvtps_pd(_mm256_castps256_ps128(d2)));
            s1 = _mm256_add_pd(s1, _mm256_cvtps_pd(_mm256_extractf128_ps(d2, 1)));
        }
        for (; j < kSegSyms - 4; j++) { const float v = p[j], nr = quant8(v); tail += (v - nr) * (v - nr); }
    }
    alignas(32) double t[4];
    _mm256_store_pd(t, _mm256_add_pd(s0, s1));
    return ((t[0] + t[1]) + (t[2] + t[3])) + tail;
}
// x86, AVX2 + FMA: c[i] = sum_k f[k] a[i + k] (the feed-forward equaliser, 65 or 129 taps), 32 outputs at a time with one broadcast tap per step:
// four independent chains and no reduction per output (the portable convCorr runs one 8-lane chain and a reduction for every output)
DECT2_AVX2_TARGET void corrAvx2(const float* a, const float* f, float* c, int n, int p) {
    int i = 0;
    for (; i + 32 <= n; i += 32) {
        __m256 s0 = _mm256_setzero_ps(), s1 = s0, s2 = s0, s3 = s0;
        const float* x = a + i;
        for (int k = 0; k < p; k++) {
            const __m256 fk = _mm256_broadcast_ss(f + k);
            s0 = _mm256_fmadd_ps(fk, _mm256_loadu_ps(x + k), s0);
            s1 = _mm256_fmadd_ps(fk, _mm256_loadu_ps(x + k + 8), s1);
            s2 = _mm256_fmadd_ps(fk, _mm256_loadu_ps(x + k + 16), s2);
            s3 = _mm256_fmadd_ps(fk, _mm256_loadu_ps(x + k + 24), s3);
        }
        _mm256_storeu_ps(c + i, s0); _mm256_storeu_ps(c + i + 8, s1); _mm256_storeu_ps(c + i + 16, s2); _mm256_storeu_ps(c + i + 24, s3);
    }
    for (; i < n; i++) {
        float s = 0;
        for (int k = 0; k < p; k++) s += f[k] * a[i + k];
        c[i] = s;
    }
}
#endif

inline float fastAtan2(float y, float x) {
    const float ax = std::fabs(x), ay = std::fabs(y);
    const float mx = std::max(ax, ay), mn = std::min(ax, ay);
    if (mx == 0.f) return 0.f;
    const float a = mn / mx, s = a * a;
    float r = (((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s) * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0) r = 3.14159274f - r;
    return y < 0 ? -r : r;
}

// Solves (A + lambda I) w = b for a symmetric positive definite A (dimension n, row-major), in place
bool solveSpd(std::vector<double>& A, std::vector<double>& b, int n) {
    for (int j = 0; j < n; j++) {
        double d = A[j * n + j];
        for (int k = 0; k < j; k++) d -= A[j * n + k] * A[j * n + k];
        if (d <= 1e-12) return false;
        d = std::sqrt(d);
        A[j * n + j] = d;
        for (int i = j + 1; i < n; i++) {
            double s = A[i * n + j];
            for (int k = 0; k < j; k++) s -= A[i * n + k] * A[j * n + k];
            A[i * n + j] = s / d;
        }
    }
    for (int i = 0; i < n; i++) { double s = b[i]; for (int k = 0; k < i; k++) s -= A[i * n + k] * b[k]; b[i] = s / A[i * n + i]; }
    for (int i = n - 1; i >= 0; i--) { double s = b[i]; for (int k = i + 1; k < n; k++) s -= A[k * n + i] * b[k]; b[i] = s / A[i * n + i]; }
    return true;
}
}

struct Core {
    // ---- configuration
    double fin = 0, fs2 = 2.0 * kSymbolRate;
    bool ok = false;
    // ---- stage A: matched filter + resampler (complex in -> 2 samples/symbol out)
    int J = 24;
    int NPH = 128;
    std::vector<float> taps;
    std::vector<float> tapsPad;      // the same in the shared-window layout (PfbPad)
    int padL = 0, padW = 0, padShift = 0;
    std::vector<float> inRe, inIm;   // input samples, split
    uint64_t inBase = 0;
    double pos = 0, step = 0;        // the next symbol's place in the input, and input samples per half symbol
    // ---- stage B: pilot loop
    double theta = 0, omega = 0, omega0 = 0;
    cf32 ph{1, 0}, rot{1, 0}, pf{0, 0};
    double pfA = 0, pfAt = 0;
    bool tracking = false;
    int goodRun = 0, badRun = 0;
    double dc = 0, pw = 0;
    bool dcInit = false;
    uint64_t levelled = 0;          // symbols since then
    static constexpr uint64_t kSettle = 500000;
    float pilotRel = 0, pfPow = 0;
    int faded = 0;
    float pilotSign = 1;   // -1: the pilot came back from a fade upside down and is followed there (pilotLoop())
    bool pilotLock = false;
    int pilotGood = 0;
    // ---- stage C: symbol clock
    // The front end works a segment (kSegSyms symbols) at a time, one complex output per symbol on the symbol clock's own instants. That holds the
    // whole channel (6 MHz in 10.76), so the few half and quarter symbols that are needed come from an eight-tap interpolation (between()).
    static constexpr int kHist = 16;
    std::vector<float> yR, yI;      // the filter's output for one segment
    std::vector<float> zR, zI;      // the same behind the pilot loop, normalised: kHist symbols of the segment before, then the segment
    std::vector<float> halfs, accE, accO;   // segment sync search: values half a symbol later, correlation averages on and between the symbols
    int lastPeak = -1, peakRun = 0;
    bool seg = false;
    double rate = 2.0, rr = 0;      // half symbols (of the nominal clock) per symbol
    int lowQ = 0;
    double syncQ = 0;
    float btw[4][8] = {};           // between(): taps for the real part 1/4, 1/2 and 3/4 symbol after a symbol, on zR ...
    float btwI[4][8] = {};          // ... and on zI
    // ---- stage D: fields
    std::vector<float> raw;         // unequalised symbols since lock
    uint64_t rawBase = 0;           // absolute symbol index of raw[0]
    uint64_t symAbs = 0;
    uint64_t segAbs = 0;            // completed segments since the symbol clock locked
    bool fieldLock = false;
    int64_t fieldStartSeg = -1;     // absolute segment index of the next field sync
    int fsMisses = 0;
    int parity = 0;                 // 1/2: last detected polarity
    int64_t lastFsSeg = -1;
    bool fsSeen = false;
    FieldDecoder dec;
    std::function<void(const uint8_t*, size_t, double)> cb;
    std::function<void(const std::vector<float>&)> levelTap;
    // ---- statistics
    AtscTelemetry t;
    std::vector<float> lastTaps;
    std::atomic<int> tsFlow{0};
    std::chrono::steady_clock::time_point lastPub;
    std::vector<float> levelsOut;
    // equaliser working state
    std::vector<float> w;
    float bias = 0;
    double gainCorr = 1.0;   // the equaliser (a minimum-mean-square one) shrinks its output a little in noise: this puts the levels back where the decoder expects them

    void configure(double rateHz) {
        fin = rateHz;
        ok = fin >= 6.5e6;
        if (!ok) return;
        step = fin / fs2;
        J = (int)std::ceil(2.4e-6 * fin) + 2;
        taps.assign((size_t)NPH * 2 * J, 0.f);
        const double Rb = kSymbolRate / 2.0;
        for (int p = 0; p < NPH; p++) {
            const double mu = (double)p / NPH;
            for (int j = -J + 1; j <= J; j++) {
                const double x = mu - j;
                const double win = std::cos(0.5 * kPi * (x) / (J + 0.5));
                taps[(size_t)p * 2 * J + (j + J - 1)] = (float)(Rb / fin * rrcValue(x / fin) * (getenv("ATSC_NOWIN") ? 1.0 : win * win));
            }
        }
        // four outputs span three symbols (the clock may run 0.5 % fast) plus the rounding of the phase
        padShift = (int)std::ceil(3.0 * 2.01 * step + 1.0);
        padW = (2 * J + padShift + 7) & ~7;
        padL = (padShift + padW + 3) & ~3;
        tapsPad.assign((size_t)NPH * padL, 0.f);
        for (int p = 0; p < NPH; p++)
            for (int j = 0; j < 2 * J; j++) tapsPad[(size_t)p * padL + padShift + j] = taps[(size_t)p * 2 * J + j];
        // Interpolation between the symbols: a low-pass (Kaiser window) about the middle of the channel, a quarter of the symbol rate above the
        // pilot. The channel reaches 0.28 of the symbol rate either side of it and its images start at 0.72: 55 dB with eight taps.
        auto bessel = [](double x) { double sum = 1, term = 1; for (int k = 1; k < 25; k++) { term *= x * x / (4.0 * k * k); sum += term; } return sum; };
        for (int q = 1; q < 4; q++) {
            double h[8], sum = 0;
            for (int j = 0; j < 8; j++) {
                const double u = q / 4.0 - (j - 3);
                h[j] = std::sin(kPi * u) / (kPi * u) * bessel(5.1 * std::sqrt(std::max(0.0, 1 - u * u / 16.0)));
                sum += h[j];
            }
            for (int j = 0; j < 8; j++) {
                const double u = q / 4.0 - (j - 3);
                btw[q][j] = (float)(h[j] / sum * std::cos(0.5 * kPi * u)); btwI[q][j] = (float)(-h[j] / sum * std::sin(0.5 * kPi * u));
            }
        }
        resetAcq();
        reset();
        startWorker();
    }

    // ---------------------------------------------------------------- stage 0: where is the pilot?
    // The pilot loop only pulls in a few tens of kHz and needs a pilot strong enough for its wide acquisition filter. Before it starts,
    // the pilot line is looked for in an averaged spectrum of the whole sample band: a channel that is not centred (a recording made
    // beside the channel) is then mixed to the centre, and a weak pilot (an echo that notches the band edge) is found to a fraction of a
    // kHz. aimPilot() then measures its frequency to about a hertz and its phase, and the loop starts on it with its narrowest gain: a wider
    // one needs a tenth of a second to calm down, and the first field sync was often missed or the first field lost, at 40 dB too.
    // A clear pilot is seen in the first kShort spectra; for a weak one kLong are averaged. Repeated while there is no segment sync (a
    // retune, a signal that appears later); every second attempt lets the loop pull in by itself, should the measured line mislead it.
    bool acqDone = false, acqPilot = false, mirrorIq = false;
    std::vector<cf32> acqBuf;
    double shiftHz = 0, acqLevel = 0;   // mixer frequency (the channel's offset from the centre), pilot amplitude relative to the signal
    uint64_t mixN = 0, noLockSamples = 0;
    float weakScale = 1.f;
    void resetAcq() { weakScale = 1.f; acqDone = false; acqPilot = false; mirrorIq = false; acqBuf.clear(); shiftHz = 0; acqLevel = 0; mixN = 0; noLockSamples = 0; acqStage = 0; acqTries = 0; }
    int acqLog2() const { int lg = 8; while ((double)(1 << lg) < fin / 1000.0) lg++; return lg; }
    static constexpr int kShort = 12, kLong = 48;
    int acqStage = 0, acqTries = 0;   // 0: the short look is still to come, 1: it found nothing sure; searches since the last segment sync
    bool aimed = false;               // the loop started on the measured frequency and phase
    static constexpr double kSearchEvery = 0.06;   // seconds without a lock before the next look
    size_t acqNeed() const { return ((size_t)1 << acqLog2()) * (size_t)(acqStage ? kLong : kShort); }
    // Impulses are limited to three times the median magnitude (the signal's own peaks hardly reach that)
    float clipLevel() const {
        std::vector<float> m;
        const size_t st = std::max<size_t>(1, acqBuf.size() / 4096);
        for (size_t i = 0; i < acqBuf.size(); i += st) { const float v = std::norm(acqBuf[i]); if (std::isfinite(v)) m.push_back(v); }
        if (m.empty()) return 0;
        std::nth_element(m.begin(), m.begin() + (std::ptrdiff_t)(m.size() / 2), m.end());
        return 9.f * m[m.size() / 2];   // of the squared magnitude
    }
    static cf32 clipped(cf32 v, float lim) { const float q = std::norm(v); return q > lim ? v * std::sqrt(lim / q) : v; }
    // The pilot's line in the buffered samples, known to be near `f` Hz (to half a bin of the search): its frequency, and its phase at sample 0
    double aimPilot(double f, float lim, bool mirror, double& phase) const {
        const size_t L = (size_t)(fin / 20e3), n = std::min(acqBuf.size() / L, (size_t)500);   // 50 us sums, 25 ms at most
        std::vector<std::complex<double>> d(n);
        const cf32 stepRot = expj(-2.0 * kPi * f / fin);
        for (size_t b = 0; b < n; b++) {
            cf32 rt = expj(-std::fmod(2.0 * kPi * f / fin * (double)(b * L), 2.0 * kPi)), sum = 0;
            for (size_t i = 0; i < L; i++) {
                const cf32 v = clipped(acqBuf[b * L + i], lim);
                if (std::isfinite(v.real()) && std::isfinite(v.imag())) sum += (mirror ? std::conj(v) : v) * rt;
                rt *= stepRot;
            }
            d[b] = std::complex<double>(sum);
        }
        const double T = (double)L / fin, df = 0.25 / (T * (double)n);
        auto at = [&](double g, size_t m, bool win) {
            std::complex<double> a = 0;
            for (size_t b = 0; b < m; b++) a += d[b] * std::polar(win ? 0.5 - 0.5 * std::cos(2 * kPi * ((double)b + 0.5) / (double)m) : 1.0, -2 * kPi * g * T * ((double)b + 0.5));
            return a;
        };
        const int R = (int)std::ceil(0.6 * fin / (double)(1 << acqLog2()) / df);
        double best = -1; int bi = 0;
        std::vector<double> pw2((size_t)(2 * R + 1));
        for (int i = -R; i <= R; i++) { const double v = std::norm(at(i * df, n, true)); pw2[(size_t)(i + R)] = v; if (v > best) { best = v; bi = i; } }
        double g = bi * df;
        if (std::abs(bi) < R && best > 0) {
            const double a = std::log(std::max(pw2[(size_t)(bi + R - 1)], 1e-300)), b = std::log(best), c = std::log(std::max(pw2[(size_t)(bi + R + 1)], 1e-300)), den = a - 2 * b + c;
            if (den < 0) g += 0.5 * (a - c) / den * df;
        }
        phase = std::arg(at(g, std::min(n, (size_t)40), false));   // from the first 2 ms: the phase wanders
        return f + g;
    }
    void acquirePilot() {
        const int lg = acqLog2(), N = 1 << lg, M = (int)(acqBuf.size() / (size_t)N);
        const float lim = clipLevel();
        std::vector<double> P((size_t)N, 0.0);
        std::vector<float> re((size_t)N), im((size_t)N), win((size_t)N);
        for (int i = 0; i < N; i++) win[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / N));
        for (int m = 0; m < M; m++) {
            bool finite = true;
            for (int i = 0; i < N; i++) {
                const cf32 v = clipped(acqBuf[(size_t)m * N + i], lim);
                re[(size_t)i] = v.real() * win[(size_t)i]; im[(size_t)i] = v.imag() * win[(size_t)i];
                if (!std::isfinite(re[(size_t)i]) || !std::isfinite(im[(size_t)i])) finite = false;
            }
            if (!finite) continue;
            fftSplit(re.data(), im.data(), lg, false);
            for (int k = 0; k < N; k++) P[(size_t)((k + N / 2) % N)] += (double)re[(size_t)k] * re[(size_t)k] + (double)im[(size_t)k] * im[(size_t)k];
        }
        // the spectrum as it is, and mirrored (I and Q swapped by the radio or the file format: the pilot is then at the upper edge)
        std::vector<double> Pm((size_t)N);
        for (int i = 0; i < N; i++) Pm[(size_t)i] = P[(size_t)((N - i) % N)];
        const double bin = fin / N;
        std::vector<double> cum((size_t)N + 1, 0.0);
        double bestScore = 0;
        int best = -1;
        bool bestMirror = false;
        std::vector<double> nb;
        // the mirrored spectrum only when the spectrum as it is has no pilot: a neighbouring channel's pilot just above the band edge (two
        // channels side by side in one wide capture) looks like a mirrored channel's pilot at the lower edge
        for (int mirror = 0; mirror < 2 && best < 0; mirror++) {
        const std::vector<double>& Q = mirror ? Pm : P;
        for (int i = 0; i < N; i++) cum[(size_t)i + 1] = cum[(size_t)i] + Q[(size_t)i];
        auto idx = [&](double f) { return (int)std::lround(f / bin) + N / 2; };
        auto meanP = [&](int a, int b) { a = std::max(a, 0); b = std::min(b, N); return b > a ? (cum[(size_t)b] - cum[(size_t)a]) / (b - a) : -1.0; };
        // the whole channel (pilot - 0.1 MHz to pilot + 5.45 MHz) must be inside the band
        const int lo = std::max(idx(-fin / 2 + 0.1e6), 3), hi = std::min(idx(fin / 2 - 5.45e6), N - 45);
        for (int i = lo; i <= hi; i++) {
            if (std::abs(i - N / 2) <= 3) continue;   // a DC spike is a line too
            if (Q[(size_t)i] < Q[(size_t)i - 1] || Q[(size_t)i] < Q[(size_t)i + 1]) continue;
            nb.assign(Q.begin() + i + 6, Q.begin() + i + 41);   // the data just above the pilot
            std::nth_element(nb.begin(), nb.begin() + nb.size() / 2, nb.end());
            const double med = nb[nb.size() / 2];
            if (med <= 0) continue;
            const double score = Q[(size_t)i] / med;
            if (score < (acqStage ? 4.0 : 16.0) || score <= bestScore) continue;
            // the shape of a VSB channel: data above the pilot, (nearly) nothing just below it
            const double inside = meanP(idx((i - N / 2) * bin + 0.5e6), idx((i - N / 2) * bin + 5.0e6));
            const double below = meanP(idx((i - N / 2) * bin - 0.6e6), idx((i - N / 2) * bin - 0.35e6));
            if (inside <= 0 || (below >= 0 && inside < 2.0 * below) || Q[(size_t)i] < 3.0 * inside) continue;   // and a line well above the data
            bestScore = score; best = i; bestMirror = mirror != 0;
        }
        }
        if (bestMirror) P.swap(Pm);
        for (int i = 0; i < N; i++) cum[(size_t)i + 1] = cum[(size_t)i] + P[(size_t)i];
        if (best < 0 && !acqStage && (acqTries % 8) == 0) { acqStage = 1; return; }   // collect more; in a lasting silence only now and then
        acqDone = true; acqStage = 0;
        const bool direct = (acqTries++ & 1) == 0;
        if (best < 0) { if (dbg) fprintf(stderr, "[atsc] pilot search: no pilot line in the band\n"); return; }
        const double a = std::log(P[(size_t)best - 1]), b = std::log(P[(size_t)best]), c = std::log(P[(size_t)best + 1]);
        const double den = a - 2 * b + c, delta = den < 0 ? std::max(-0.5, std::min(0.5, 0.5 * (a - c) / den)) : 0.0;
        const double fp = ((double)(best - N / 2) + delta) * bin;
        double line = 0;
        for (int k = -2; k <= 2; k++) line += P[(size_t)(best + k)];
        nb.assign(P.begin() + best + 6, P.begin() + best + 41);
        std::nth_element(nb.begin(), nb.begin() + nb.size() / 2, nb.end());
        line -= 5 * nb[nb.size() / 2];
        acqLevel = std::sqrt(std::max(0.0, line) / std::max(cum[(size_t)N], 1e-30));
        double phase = 0;
        const double newShift = aimPilot(fp, lim, bestMirror, phase) - kPilotHz;
        if (dbg) fprintf(stderr, "[atsc] pilot search: line at %.0f Hz (score %.1f, level %.3f), channel offset %.0f Hz\n", fp, bestScore, acqLevel, newShift);
        // a weak pilot has less signal to noise ratio in the loop: the narrow loop is narrowed further, by its power below normal (0.25)
        weakScale = (float)std::max(0.08, std::min(1.0, std::pow(acqLevel / 0.25, 2)));
        // (the loop may have come to the pilot by itself meanwhile: then it stays there)
        const bool restart = !seg || std::fabs(newShift - shiftHz - (omega - omega0) * fs2 / (2.0 * kPi)) > 1000.0 || bestMirror != mirrorIq;
        if (bestMirror && dbg) fprintf(stderr, "[atsc] pilot search: the spectrum is mirrored (I and Q swapped)\n");
        acqPilot = true;
        if (restart) {
            shiftHz = newShift; mixN = 0; mirrorIq = bestMirror;
            reset();
            tracking = true;   // the frequency is known: no wide loop
            aimed = direct;
            if (direct) ph = expj(-std::fmod(phase + 2.0 * kPi * kPilotHz / fin * pos, 2.0 * kPi));
        }
    }
    // (x conjugated when sgn is -1) * exp(j w n) into the split rows: the phase is exact at the start of every block of 1024 samples, and inside a
    // block comes from a table of exp(j w k) (kept while the frequency stays), so the loop has no chain of products and vectorises
    std::vector<float> mixTr, mixTi;
    double mixTabHz = 0;
    void mixSplit(const float* __restrict x, size_t n, float sgn, float* __restrict pr, float* __restrict pi) {
        constexpr size_t kB = 1024;
        const double w = -2.0 * kPi * shiftHz / fin;
        if (mixTr.size() != kB || mixTabHz != shiftHz) {
            mixTr.resize(kB); mixTi.resize(kB); mixTabHz = shiftHz;
            for (size_t k = 0; k < kB; k++) { mixTr[k] = (float)std::cos(w * (double)k); mixTi[k] = (float)std::sin(w * (double)k); }
        }
        const float* __restrict tr = mixTr.data();
        const float* __restrict ti = mixTi.data();
        for (size_t i0 = 0; i0 < n; i0 += kB) {
            const size_t e = std::min(n - i0, kB);
            const cf32 c = expj(std::fmod(w * (double)mixN, 2.0 * kPi));
            const float cr = c.real(), ci = c.imag();
            const float* __restrict xp = x + 2 * i0;
            float* __restrict orr = pr + i0;
            float* __restrict oi = pi + i0;
            for (size_t k = 0; k < e; k++) {
                const float rr = cr * tr[k] - ci * ti[k], ri = cr * ti[k] + ci * tr[k], a = xp[2 * k], b = sgn * xp[2 * k + 1];
                orr[k] = a * rr - b * ri; oi[k] = a * ri + b * rr;
            }
            mixN += e;
        }
    }

    void reset() {
        inRe.clear(); inIm.clear(); inBase = 0; pos = J;
        omega0 = 2.0 * kPi * kPilotHz / fs2; omega = omega0; theta = 0; ph = cf32(1, 0); rot = expj(-omega); pf = cf32(0, 0);
        const double fsym = 0.5 * fs2;
        pfA = 1.0 - std::exp(-1.0 / (fsym * 5e-6)); pfAt = 1.0 - std::exp(-1.0 / (fsym * 40e-6)); tracking = false; aimed = false; goodRun = badRun = 0;
        dcInit = false; dc = 0; pw = 0; pilotLock = false; pilotGood = 0; pilotRel = 0; pfPow = 0; faded = 0; pilotSign = 1;
        yR.assign(kSegSyms, 0.f); yI = yR; zR.assign(kHist + kSegSyms, 0.f); zI = zR; halfs.assign(kSegSyms, 0.f);
        accE.assign(kSegSyms, 0.f); accO = accE; lastPeak = -1; peakRun = 0;
        seg = false; rate = 2.0; rr = 0; lowQ = 0; syncQ = 0;
        raw.clear(); rawBase = 0; symAbs = 0; segAbs = 0; gainCorr = 1.0;
        fieldLock = false; fieldStartSeg = -1; fsMisses = 0; lastFsSeg = -1; fsSeen = false; pendingStart = -1;
        workerReset(true);
        tsFlow = 0;
        AtscTelemetry keep;
        keep.seq = t.seq;
        t = keep;
        t.valid = true;
        {   // the reports start again too; their numbers go on
            std::scoped_lock lk(mu, dmu, om);
            epoch++;
            const uint64_t seq = decOut.seq;
            decOut = DecOut();
            decOut.seq = seq;
            t.seq = pub.seq;
            pub = t;
            outQ.clear();
        }
        ocv.notify_all();
    }

    // ---------------------------------------------------------------- stage A + B
    double tPfb = 0, tCd = 0, tDec = 0, tLs = 0, tEq = 0, tVit = 0;
    static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
    void processInput(std::vector<cf32>& in, size_t n_) {
        (void)n_;
        if (!acqDone) {
            acqBuf.insert(acqBuf.end(), in.begin(), in.end());
            if (acqBuf.size() < acqNeed()) return;
            acquirePilot();
            if (!acqDone) return;
            in.swap(acqBuf);
            std::vector<cf32>().swap(acqBuf);
        }
        if (fieldLock || (pilotLock && seg)) { noLockSamples = 0; acqTries = 0; }
        else if ((noLockSamples += in.size()) > (uint64_t)((seg ? 0.5 : kSearchEvery) * fin)) { noLockSamples = 0; acqDone = false; }   // look again on the next block
        DECT2_STAGE_VAR(stMix, "atsc.mix");
        {   // split into the two rows: one resize, then plain stores (a push_back per sample re-checks the capacity twice for every sample), with the
            // mirror (conjugate) and the mixer to the channel centre in the same pass
            const size_t at = inRe.size();
            inRe.resize(at + in.size()); inIm.resize(at + in.size());
            float* __restrict pr = inRe.data() + at; float* __restrict pi = inIm.data() + at;
            const float* __restrict x = reinterpret_cast<const float*>(in.data());
            const float sgn = mirrorIq ? -1.f : 1.f;
            if (shiftHz != 0) mixSplit(x, in.size(), sgn, pr, pi);
            else for (size_t i = 0; i < in.size(); i++) { pr[i] = x[2 * i]; pi[i] = sgn * x[2 * i + 1]; }
        }
        stMix.stop();
        size_t done = 0;   // segments
        while (pos + (kSegSyms - 1) * 2.01 * step + padW + 2 < (double)(inBase + inRe.size())) { segment(); done++; }
        const int64_t keepFrom = ifloor(pos) - J - 1;
        if (keepFrom > (int64_t)inBase) {
            const size_t drop = std::min((size_t)(keepFrom - (int64_t)inBase), inRe.size());
            inRe.erase(inRe.begin(), inRe.begin() + drop);
            inIm.erase(inIm.begin(), inIm.begin() + drop);
            inBase += drop;
        }
        if (!done) return;
        // pilot lock: the filtered carrier sits on the real axis and is strong enough; once it has for a while the loop is narrowed
        {
            const double lvl = std::sqrt(std::max(pw, 1e-12));
            const float pr = pilotSign * pf.real();
            pilotRel = (float)(pr / lvl);
            const bool good = std::fabs(pf.imag()) < (tracking ? 0.35 : 0.5) * std::fabs(pr) && pr > 0.06 * std::sqrt(weakScale) * lvl;
            const int nUpd = (int)(done * (kSegSamples / 4));
            if (good) { goodRun += nUpd; badRun = 0; } else { badRun += nUpd; goodRun = 0; }
            if (!tracking && goodRun > 60000) { tracking = true; }          // ~11 ms of a steady pilot
            if (tracking && badRun > 120000 && !acqPilot && !fieldLock) { tracking = false; }   // a weak pilot found by the search never locks the wide loop
            if (badRun > 120000 && !fieldLock) aimed = false;
            pilotLock = tracking && goodRun > 20000;
        }
    }

    // One segment's time of input: matched filter at the symbols, pilot loop, gain, then the search for the segment sync or the segment itself
    void segment() {
        const double tA = now();
        const double stepS = rate * step;
        {
            DECT2_STAGE("atsc.filter");
            PfbPad pad;
            pad.t = tapsPad.data(); pad.L = padL; pad.W = padW; pad.shift = padShift; pad.avail = inRe.size();
            pfbBlock(taps.data(), J, NPH, inRe.data(), inIm.data(), (int64_t)inBase, pos, stepS, 0, (size_t)kSegSyms, yR.data(), yI.data(), pad);
        }
        pos += kSegSyms * stepS;
        std::copy(zR.end() - kHist, zR.end(), zR.begin());
        std::copy(zI.end() - kHist, zI.end(), zI.begin());
        { DECT2_STAGE("atsc.pll"); pilotLoop(yR.data(), yI.data(), &zR[kHist], &zI[kHist]); }
        { DECT2_STAGE("atsc.agc"); level(&zR[kHist], &zI[kHist]); }
        const double tB = now();
        tPfb += tB - tA;
        DECT2_STAGE("atsc.symclock");
        if (dbg && (++stageCnt % 1600) == 0) fprintf(stderr, "[atsc] stage C: seg %d rate %.5f segAbs %llu inBase %llu pos %.0f\n", (int)seg, rate, (unsigned long long)segAbs, (unsigned long long)inBase, pos);
        if (seg) { symAbs += kSegSyms; onSegment(); } else searchSync();
        tCd += now() - tB;
    }
    // the symbol clock moves by `half` half symbols: the pilot turns on meanwhile
    void moveClock(double half) { pos += half * step; ph *= expj(-omega * half); }

    // The pilot loop works in blocks of kPllN symbols: its bandwidth (a few kHz, up to 30 kHz while acquiring) is far below the block rate
    // (1.3 MHz), so the phase detector runs once per block with its gains scaled by kPllScale (the loop was written for a detector every two
    // symbols), and the phases of the symbols in a block and the pilot filter over them are computed without a chain.
    static constexpr int kPllN = 8;
    static_assert(kSegSyms % kPllN == 0, "whole blocks in a segment");
    void pilotLoop(const float* xr, const float* xi, float* zr, float* zi) {
        constexpr float kPllScale = kPllN / 2.f;
        float pfw[kPllN];   // weights of the block's symbols in the pilot filter after the block: pfa * pfb^(kPllN - 1 - i)
        const float pfa = (float)(tracking ? pfAt : pfA), pfb = 1.f - pfa;
        float pfbN = 1.f;
        for (int i = kPllN - 1; i >= 0; i--) { pfw[i] = pfa * pfbN; pfbN *= pfb; }
        float phr = ph.real(), phi = ph.imag(), pfr = pf.real(), pfi = pf.imag();
        // rot: the phase step per symbol, exact at the start of every segment, with every change of the frequency in it from the next block on; and
        // from it the phases of the symbols in a block, rot^0 .. rot^3 and rot^4. The changes must not be kept back for a few blocks to save work: the
        // loop has little phase margin (its two corners and the pilot filter's lie close together until it is narrowed), and a delay of 4 and 16
        // blocks made its phase a fifth noisier, which cost three times the packets in the first fields after a lock near the threshold.
        rot = expj(-omega * rate);
        const double lim = 2.0 * kPi * 60e3 / fs2;   // no real carrier offset is larger; keeps the loop from wandering off in noise
        alignas(16) float Rr[4], Ri[4];
        float r4r = 0, r4i = 0;
        auto powers = [&] {
            Rr[0] = 1; Ri[0] = 0; Rr[1] = rot.real(); Ri[1] = rot.imag();
            for (int b = 2; b < 4; b++) { Rr[b] = Rr[b - 1] * Rr[1] - Ri[b - 1] * Ri[1]; Ri[b] = Rr[b - 1] * Ri[1] + Ri[b - 1] * Rr[1]; }
            r4r = Rr[2] * Rr[2] - Ri[2] * Ri[2]; r4i = 2 * Rr[2] * Ri[2];
        };
        // tracking gain of the pilot loop: 0.0035, and 0.0015 once the pilot has been steady for about 0.1 s. The phase jitter of the wider
        // loop leaks the quadrature component into the levels and cost about 0.5 dB at the threshold (15.0 dB: 3.6 % bad packets at 0.0035,
        // none at 0.0015), and the narrow one also copes better with oscillator phase noise (a 20 Hz Wiener linewidth at 25 dB: 20 % bad
        // packets against 67 %); a start on the measured phase needs only that; the wide one is needed to settle (a -1.5 dB echo at 8 us never locked with the narrow loop from the start)
        const float gain = tracking ? (aimed || goodRun > 600000 ? kPaN : kPa) : 0.035f, power = (float)std::max(pw, 1e-12), perPower = 16.f / power;
#if defined(__GNUC__) && !defined(DECT2_NO_SIMD)
        typedef float v4 __attribute__((vector_size(16)));
        auto ld = [](const float* q) { v4 v; std::memcpy(&v, q, 16); return v; };
        const v4 w0 = ld(pfw), w1 = ld(pfw + 4);
#endif
        for (int k = 0; k < kSegSyms; k += kPllN) {
            powers();
#if defined(__GNUC__) && !defined(DECT2_NO_SIMD)
            const v4 rr4 = ld(Rr), ri4 = ld(Ri);
#endif
            const float p1r = phr * r4r - phi * r4i, p1i = phr * r4i + phi * r4r;
            float sr = pfbN * pfr, si = pfbN * pfi;
#if defined(__GNUC__) && !defined(DECT2_NO_SIMD)
            {   // the eight symbols as two vectors
                const v4 xr0 = ld(xr + k), xi0 = ld(xi + k), xr1 = ld(xr + k + 4), xi1 = ld(xi + k + 4);
                const v4 a0 = phr * rr4 - phi * ri4, b0 = phr * ri4 + phi * rr4, a1 = p1r * rr4 - p1i * ri4, b1 = p1r * ri4 + p1i * rr4;
                const v4 zr0 = xr0 * a0 - xi0 * b0, zi0 = xr0 * b0 + xi0 * a0, zr1 = xr1 * a1 - xi1 * b1, zi1 = xr1 * b1 + xi1 * a1;
                std::memcpy(zr + k, &zr0, 16); std::memcpy(zr + k + 4, &zr1, 16); std::memcpy(zi + k, &zi0, 16); std::memcpy(zi + k + 4, &zi1, 16);
                const v4 ar = w0 * zr0 + w1 * zr1, ai = w0 * zi0 + w1 * zi1;
                sr += (ar[0] + ar[1]) + (ar[2] + ar[3]); si += (ai[0] + ai[1]) + (ai[2] + ai[3]);
            }
#else
            for (int i = 0; i < kPllN; i++) {
                const float ar = i < 4 ? phr : p1r, ai = i < 4 ? phi : p1i;
                const float pr = ar * Rr[i & 3] - ai * Ri[i & 3], pi = ar * Ri[i & 3] + ai * Rr[i & 3];
                zr[k + i] = xr[k + i] * pr - xi[k + i] * pi; zi[k + i] = xr[k + i] * pi + xi[k + i] * pr;
                sr += pfw[i] * zr[k + i]; si += pfw[i] * zi[k + i];
            }
#endif
            pfr = sr; pfi = si;
            // An echo as strong as the signal that turns past it takes the pilot through zero, and it comes back turned by half a turn while nothing
            // else has changed. The loop then follows it as it is: to turn it back took the phase, the frequency and the symbol clock along, and the
            // equaliser lost three or four fields at every such fade.
            if (faded > 0 && fieldLock) pilotSign = sr < 0 ? -1.f : 1.f;
            const float e = std::max(-1.2f, std::min(1.2f, fastAtan2(pilotSign * si, pilotSign * sr)));
            pfPow += 0.001f * (sr * sr + si * si - pfPow);   // over 0.7 ms
            // a pilot weakened by an echo (its phase then carries more of the data's noise): the loop is as much slower as the pilot is weaker
            // (until the fields are found it goes by the pilot search: a loop whose gain moves before it has settled may never settle)
            const float fade = !fieldLock ? weakScale : std::max(0.01f, std::min(1.f, perPower * pfPow));
            const float alpha = tracking ? gain * fade : gain, beta = alpha * alpha * (tracking ? 0.25f : 0.0625f);
            float xa = kPllScale * alpha * e;       // phase correction, at most about 0.17 rad: a small-angle rotation is exact enough
            // a moving echo can turn the pilot through zero: it comes back with another phase, and the loop goes there no faster (60 Hz) than the
            // equaliser can follow the turn of everything else
            // (not in the first 46 ms, when the average is still on its way up from nothing)
            if (levelled >= kSettle && pfPow < 0.0036f * power) faded = 54000;   // 40 ms
            if (faded > 0) { faded--; if (fieldLock) xa = std::max(-2.8e-4f, std::min(2.8e-4f, xa)); }
            const float xb = kPllScale * beta * e;   // per half symbol
            const double om = std::max(omega0 - lim, std::min(omega0 + lim, omega + xb));
            const float dw = (float)(2.0 * (om - omega));
            omega = om;
            rot *= cf32(1.f - 0.5f * dw * dw, -dw);
            // on to the next block, turned by xa, the length pulled back to 1
            const float qr = p1r * r4r - p1i * r4i, qi = p1r * r4i + p1i * r4r, len = 1.5f - 0.5f * (qr * qr + qi * qi), c = len * (1.f - 0.5f * xa * xa), t = len * xa;
            phr = qr * c + qi * t; phi = qi * c - qr * t;
        }
        ph = cf32(phr, phi);
        pf = cf32(pfr, pfi);
        if (dbg && (++dbgCnt % 1200) == 0) fprintf(stderr, "[atsc] pll cfo=%.0f Hz |pf|=%.3f re=%.3f im=%.3f pw=%.3f dc=%.3f\n", (omega - omega0) * fs2 / (2 * kPi), math::mag(pf), pfr, pfi, pw, dc);
    }

    // DC (the pilot) out of the real part, and the gain; both move by a few parts in 10^5 over 32 symbols and are updated once per block of those
    void level(float* zr, float* zi) {
        if (!dcInit) {
            double m = 0, p = 0;
            for (int i = 0; i < kSegSyms; i++) m += zr[i];
            m /= kSegSyms;
            for (int i = 0; i < kSegSyms; i++) p += (zr[i] - m) * (zr[i] - m);
            dc = m; pw = p / kSegSyms; dcInit = true; levelled = 0;
        }
        constexpr int kB = 32;
        static_assert(kSegSyms % kB == 0, "whole blocks in a segment");
        // quick for the first 46 ms: the pilot loop has not settled in the first segments, and what they put into the average has to
        // go again (the slow average alone kept it for 0.1 s, over the first fields)
        levelled += kSegSyms;
        const double a = levelled < kSettle ? 3.0 / (double)std::max<uint64_t>(levelled, 3 * kSegSyms) : 8e-7;
        for (int i0 = 0; i0 < kSegSyms; i0 += kB) {
            const float dcf = (float)dc, gf = (float)(4.58 / std::sqrt(std::max(pw, 1e-12)));
            float* x = zr + i0;
            float* y = zi + i0;
            float s[4] = {}, q[4] = {};
            for (int i = 0; i < kB; i += 4) for (int l = 0; l < 4; l++) { const float c = x[i + l] - dcf; s[l] += c; q[l] += c * c; x[i + l] = c * gf; y[i + l] *= gf; }
            const double sum = (s[0] + s[1]) + (s[2] + s[3]);   // about dc
            dc += a * sum;
            pw += a * ((q[0] + q[1]) + (q[2] + q[3]) - kB * pw);
        }
    }
    const float kPa = getenv("ATSC_PA") ? (float)atof(getenv("ATSC_PA")) : 0.0035f, kPaN = getenv("ATSC_PAN") ? (float)atof(getenv("ATSC_PAN")) : 0.0015f;   // pilotLoop()
    double kpT = getenv("ATSC_KP") ? atof(getenv("ATSC_KP")) : 0.003, kiT = getenv("ATSC_KI") ? atof(getenv("ATSC_KI")) : 1e-5;
    bool dbg = getenv("ATSC_DBG") != nullptr;
    long dbgCnt = 0, stageCnt = 0;

    // ---------------------------------------------------------------- stage C: symbol clock
    // the real part q quarters of a symbol after symbol m of the segment (-13 <= m)
    float between(int m, int q) const {
        const float* r = &zR[(size_t)(kHist + m - 3)];
        const float* i = &zI[(size_t)(kHist + m - 3)];
        float s = 0;
        for (int j = 0; j < 8; j++) s += btw[q][j] * r[j] + btwI[q][j] * i[j];
        return s;
    }

    std::vector<float> searchMags;   // scratch of the segment sync search (kept: no allocation per search)
    static constexpr int kBack = 8;  // the search works on the segment's time shifted back by this many symbols (the interpolation looks ahead)
    float accAt(int i) const { return (i & 1 ? accO : accE)[(size_t)(i >> 1)]; }
    void searchSync() {
        // correlate the sync pattern at every half symbol, averaged over segments
        {
            const float* __restrict r = &zR[kHist - kBack - 3];
            const float* __restrict q = &zI[kHist - kBack - 3];
            const float *a = btw[2], *b = btwI[2];
            const float a0 = a[0], a1 = a[1], a2 = a[2], a3 = a[3], a4 = a[4], a5 = a[5], a6 = a[6], a7 = a[7];
            const float b0 = b[0], b1 = b[1], b2 = b[2], b3 = b[3], b4 = b[4], b5 = b[5], b6 = b[6], b7 = b[7];
            halfs.resize((size_t)kSegSyms + 3);
            float* __restrict h = halfs.data();
            for (int m = 0; m < kSegSyms + 3; m++)
                h[m] = ((a0 * r[m] + a1 * r[m + 1]) + (a2 * r[m + 2] + a3 * r[m + 3])) + ((a4 * r[m + 4] + a5 * r[m + 5]) + (a6 * r[m + 6] + a7 * r[m + 7]))
                     + ((b0 * q[m] + b1 * q[m + 1]) + (b2 * q[m + 2] + b3 * q[m + 3])) + ((b4 * q[m + 4] + b5 * q[m + 5]) + (b6 * q[m + 6] + b7 * q[m + 7]));
            const float* __restrict d = r + 3;
            float* __restrict e = accE.data();
            float* __restrict o = accO.data();
            for (int m = 0; m < kSegSyms; m++) e[m] += (1.f / 12.f) * ((d[m] - d[m + 1] - d[m + 2] + d[m + 3]) - e[m]);
            for (int m = 0; m < kSegSyms; m++) o[m] += (1.f / 12.f) * ((h[m] - h[m + 1] - h[m + 2] + h[m + 3]) - o[m]);
        }
        float mx[4] = {-1e30f, -1e30f, -1e30f, -1e30f};
        for (int i = 0; i < kSegSyms; i += 4) for (int l = 0; l < 4; l++) { const float v = accE[(size_t)(i + l)], w = accO[(size_t)(i + l)], u = v > w ? v : w; mx[l] = u > mx[l] ? u : mx[l]; }
        // Only a peak that passes the absolute test is looked at: on noise or an empty channel there is hardly ever one
        int m = 0;
        bool strong = false;
        if (std::max({mx[0], mx[1], mx[2], mx[3]}) > 8.f) {
            for (int i = 1; i < kSegSamples; i++) if (accAt(i) > accAt(m)) m = i;
            // noise level of the correlation: the median magnitude away from the peak (a second peak caused by an echo must not count)
            searchMags.clear();
            for (int i = 0; i < kSegSamples; i++) {
                int dd = std::abs(i - m); dd = std::min(dd, kSegSamples - dd);
                if (dd > 8) searchMags.push_back(std::fabs(accAt(i)));
            }
            std::nth_element(searchMags.begin(), searchMags.begin() + searchMags.size() / 2, searchMags.end());
            strong = accAt(m) > 5.0 * 1.4826 * searchMags[searchMags.size() / 2];
        }
        if (strong && lastPeak >= 0 && std::min(std::abs(m - lastPeak), kSegSamples - std::abs(m - lastPeak)) <= 1) peakRun++;
        else peakRun = strong ? 1 : 0;
        lastPeak = strong ? m : -1;
        if (peakRun < 6) return;
        const float a0 = accAt((m + kSegSamples - 1) % kSegSamples), a1 = accAt(m), a2 = accAt((m + 1) % kSegSamples);
        const double den = a0 - 2 * a1 + a2;
        double to = m - 2 * kBack + (den != 0 ? 0.5 * (a0 - a2) / den : 0.0);   // half symbols from here to the next one
        if (to < 0) to += kSegSamples;
        moveClock(to);
        rate = 2.0; rr = 0; lowQ = 0;
        if (dbg) fprintf(stderr, "[atsc] segment sync acquired (peak %.1f, bin %d)\n", a1, m);
        seg = true; segAbs = 0; symAbs = 0; raw.clear(); rawBase = 0;
        fieldLock = false; fieldStartSeg = -1; fsMisses = 0; lastFsSeg = -1; pendingStart = -1;
        workerReset();
    }

    // ---------------------------------------------------------------- segment / field level
    static constexpr int kSyW = 14, kSyN = 2 * kSyW + 7, kSyR = 8;   // half samples kept before the sync pattern, in all, and searched for its best place
    float syT[kSyN] = {};
    static constexpr int64_t kFastSegs = 60;   // the wide loop: its jitter costs packets when the first field follows at once
    void onSegment() {
        // The clock starts on the ideal sync pattern: the early-late difference of the correlation with +,-,-,+ in a wide loop. From kFastSegs on the
        // timing error is the shift of this segment's sync waveform against the average of the last ones, whatever shape the channel gives it: with
        // strong echoes and a turned pilot the ideal pattern's early-late difference has its zero elsewhere, or none, and the clock ran away from the
        // sync. The average itself is held near its strongest correlation with the pattern by a slow pull.
        bool lost = false;
        const float* const syms = &zR[kHist];
        if (segAbs > 0) {   // the symbols before the first segment are not the ones before it on the air: the clock was moved
            const double nSeg = (double)segAbs + 1;
            const bool start = (int64_t)segAbs < kFastSegs;
            float cur[kSyN];
            static_assert(kSyW % 2 == 0, "even k: on a symbol");
            for (int k = 0; k < kSyN; k++) cur[k] = k & 1 ? between((k - 1 - kSyW) / 2, 2) : syms[(k - kSyW) / 2];
            // the wide loop, then narrower and narrower: the data symbols next to the sync pattern make each single measurement noisy and a wide loop
            // would turn that into timing jitter
            const double kp = start ? 0.12 : std::max(kpT, 12.0 / nSeg), ki = start ? 0.01 : std::max(kiT, kp * kp / 3), mu = std::max({1.0 / nSeg, start ? 1.0 / 64 : kp / 3, 1.0 / 100});
            double err = 0;   // in half symbols, late: positive
            if (start) {
                static const float pat[4] = {1, -1, -1, 1};
                double e = 0, q = 0;
                for (int j = 0; j < 4; j++) { e += pat[j] * (between(j, 1) - between(j - 1, 3)); q += pat[j] * syms[j]; }
                err = -e / 16.8;
                q /= 20.0;
                syncQ += 0.1 * (q - syncQ);
                lowQ = q < 0.3 ? lowQ + 1 : 0;
                lost = lowQ > 12;
                if ((int64_t)segAbs == kFastSegs - 1) { syncQ = 1; lowQ = 0; }
            } else {
                double num = 0, den = 0, cc = 0, tt = 0;
                for (int k = 1; k + 1 < kSyN; k++) {
                    const double dT = 0.5 * (syT[k + 1] - syT[k - 1]);
                    num += dT * (cur[k] - syT[k]); den += dT * dT;
                    tt += (double)syT[k] * syT[k]; cc += (double)syT[k] * cur[k];
                }
                err = std::max(-1.0, std::min(1.0, num / std::max(den, 8.0)));
                // where the pattern correlates best, in half symbols from where it is sampled now
                int bk = 0; double bc = 0, cp[2 * kSyR + 1];
                for (int o = -kSyR; o <= kSyR; o++) { const float* q = &syT[kSyW + o]; const double c = std::fabs((double)q[0] - q[2] - q[4] + q[6]); cp[o + kSyR] = c; if (c > bc) { bc = c; bk = o; } }
                double off = bk;
                if (std::abs(bk) < kSyR) { const double l = cp[bk + kSyR - 1], r = cp[bk + kSyR + 1], dn = l - 2 * bc + r; if (dn < 0) off += 0.5 * (l - r) / dn; }
                err -= 0.1 * std::max(-1.0, std::min(1.0, off));
                // lost: the average no longer matches what comes in, or there is no pattern in it
                tt = std::max(tt - 21.0 * (kSyN - 2) * mu / (2 - mu), 0.1 * tt);   // without the noise in the average
                const double n = std::max(12.0, std::min(200.0, 24.0 * 130.0 / std::max(tt, 1.0)));
                syncQ += (cc / std::max(tt, 1e-6) - syncQ) / n;
                lowQ = bc < 2.9 ? lowQ + 1 : 0;
                // (a passing echo can weaken the pattern for some 20 ms while the waveform stays what it was: with the fields found, their syncs decide)
                lost = syncQ < 0.2 || lowQ > (fieldLock ? 4 * kFieldSegs : 40);
                if (lost && dbg) fprintf(stderr, "[atsc] sync waveform: match %.2f, energy %.0f, pattern %.1f\n", syncQ, tt, bc);
            }
            const float dtau = (float)(-kp * err);
            moveClock(dtau);
            rr -= ki * err / kSegSyms;
            rr = std::max(-0.01, std::min(0.01, rr));
            rate = 2.0 + rr;
            // the average keeps its place in time: it is resampled to where the clock now samples
            float sh[kSyN];
            for (int k = 0; k < kSyN; k++) sh[k] = syT[k] + (float)mu * (cur[k] - syT[k]);
            for (int k = 0; k < kSyN; k++) syT[k] = sh[k] + dtau * 0.5f * (sh[std::min(k + 1, kSyN - 1)] - sh[std::max(k - 1, 0)]);
        }
        if (lost) { if (dbg) fprintf(stderr, "[atsc] segment sync lost at segment %llu\n", (unsigned long long)segAbs); seg = false; if (pilotSign < 0) { pilotSign = 1; ph = -ph; pf = -pf; dc = -dc; } std::fill(accE.begin(), accE.end(), 0.f); std::fill(accO.begin(), accO.end(), 0.f); lastPeak = -1; peakRun = 0; fieldLock = false; workerReset(); t.lockLosses++; return; }
        raw.insert(raw.end(), syms, syms + kSegSyms);
        segAbs++;
        checkFieldSync();
        publish(false);
    }

    // Field sync in the segment that just completed (the last one of raw): the correlation with its PN511 at up to 40 symbols around the place the
    // segment sync gives, so that an echo cannot hide it. `sure`: standard deviations of random data it has to stand out by.
    bool fieldSyncAt(int* par, double sure) {
        constexpr int R = 40;
        const int n = (int)raw.size();
        if (n < 2 * kSegSyms) return false;
        const float* s = &raw[(size_t)(n - kSegSyms)];
        static const std::vector<float> pn = [] { std::vector<float> v; for (int j = 0; j < 511; j++) v.push_back(kPn511[j] ? 1.f : -1.f); for (int j = 0; j < 63; j++) v.push_back(kPn63[j] ? 1.f : -1.f); return v; }();
        double m = 0, p = 0;
        for (int i = 0; i < kSegSyms; i++) { m += s[i]; p += (double)s[i] * s[i]; }
        m /= kSegSyms; p = p / kSegSyms - m * m;
        float c[2 * R + 1], q[2 * R + 1];
        convCorr(s + 4 - R, pn.data(), c, 1, 2 * R + 1, 511);
        double mx = 0;
        for (float& v : c) { v -= (float)m; mx = std::max(mx, (double)std::fabs(v)); }   // the sequence sums to one
        if (mx * mx < sure * sure * 511.0 * p) return false;
        convCorr(s + 4 + 511 + 63 - R, pn.data() + 511, q, 1, 2 * R + 1, 63);   // the middle PN63 changes its sign from field to field
        double w = 0;
        for (int l = 0; l <= 2 * R; l++) if (std::fabs(c[l]) > 0.4 * mx) w += (double)c[l] * (q[l] - m);
        *par = w >= 0 ? 1 : 2;
        return true;
    }

    void checkFieldSync() {
        DECT2_STAGE("atsc.fieldsync");
        const int64_t thisSeg = (int64_t)segAbs - 1;   // the segment that just completed
        if (!fieldLock) {
            int par = 0;
            if (fieldSyncAt(&par, 6.0)) {
                if (lastFsSeg >= 0 && thisSeg - lastFsSeg == kFieldSegs) {
                    // two field syncs one field apart: the field that began at lastFsSeg is complete
                    fieldLock = true; fsMisses = 0;
                    pendingStart = lastFsSeg; pendingParity = lastFsParity;
                    nextFs = thisSeg; nextParity = par; parity = par;
                    finishFieldAt(thisSeg);
                } else { lastFsSeg = thisSeg; lastFsParity = par; }
            } else if (lastFsSeg >= 0 && thisSeg - lastFsSeg > 2 * kFieldSegs) lastFsSeg = -1;
        } else if (thisSeg == nextFs) {
            int par = 0;
            if (fieldSyncAt(&par, 4.5)) { fsMisses = 0; nextParity = par; parity = par; }
            else {
                t.fieldSyncMisses++;
                nextParity = 3 - pendingParity;   // the polarity alternates every field
                if (++fsMisses > 3) { if (dbg) fprintf(stderr, "[atsc] field sync lost at segment %lld\n", (long long)thisSeg); fieldLock = false; lastFsSeg = -1; pendingStart = -1; workerReset(); t.lockLosses++; return; }
            }
            finishFieldAt(thisSeg);
        }
        trimRaw();
    }
    int64_t pendingStart = -1, nextFs = -1, lastFsParity = 0;
    int pendingParity = 1, nextParity = 1;

    void finishFieldAt(int64_t thisSeg) {
        decodeField(pendingStart, pendingParity);
        pendingStart = thisSeg;
        pendingParity = nextParity;
        nextFs = thisSeg + kFieldSegs;
    }

    void trimRaw() {
        // keep the previous field's tail for the equaliser history plus everything not yet decoded
        // (before the field lock: from the one field sync seen so far, or the first field would be gone when the second one confirms it)
        const int64_t keepSeg = (pendingStart >= 0 ? pendingStart : lastFsSeg >= 0 ? lastFsSeg : (int64_t)segAbs) - 2;
        const int64_t dropSegs = keepSeg - (int64_t)(rawBase / kSegSyms);
        if (dropSegs > 40) {
            raw.erase(raw.begin(), raw.begin() + (size_t)dropSegs * kSegSyms);
            rawBase += (uint64_t)dropSegs * kSegSyms;
        }
    }

    float rawAt(int64_t symIndex) const {   // absolute symbol index since lock; zero outside the buffer
        const int64_t k = symIndex - (int64_t)rawBase;
        if (k < 0 || k >= (int64_t)raw.size()) return 0.f;
        return raw[(size_t)k];
    }

    // ---------------------------------------------------------------- field worker
    // The per-field work (equaliser fit, filtering, trellis decoding, Reed-Solomon) runs on its own thread so that the sample thread only
    // does the resampler, the pilot loop and the symbol clock. Fields are processed strictly in order (the de-interleaver needs that).
    // afterGap: fields before this one were dropped (or the lock was lost and found again): the decoder restarts at it, the equaliser starts
    // from the taps it had. behind: the worker had at least two more fields waiting when it took this one (it then sheds optional work).
    struct Job { int64_t f0 = 0; int parity = 1; int64_t base = 0; std::vector<float> s; bool afterGap = false, behind = false; uint64_t epoch = 0; };
    struct DecOut {
        uint64_t fields = 0, segments = 0, rsClean = 0, rsCorrected = 0, rsFailed = 0;
        double snr = 0, dataSnr = 0, segErr = 0;
        bool eqTrained = false;
        AtscMhStatus mh;
        std::vector<float> taps, levels;
        uint64_t seq = 0;
        double load = 0;   // the worker's time per field over the field's own duration, averaged (1 = just keeping up)
    };
    std::thread worker;
    std::mutex jm;
    std::condition_variable jcv;
    std::deque<Job> jobs;
    bool stopW = false, decResetReq = true, decResetFull = true, working = false;
    std::atomic<bool> blocking{false};   // wait for the worker instead of dropping fields (files, tests)
    std::condition_variable jspace;
    DecOut decOut;
    // Counts the resets. The worker may still be at a field of the channel before when reset() comes: what it finds must not be reported or delivered as
    // the new channel's (the scan took the old field sync, under a new number, for that of a bare carrier). Changed under dmu and om
    std::atomic<uint64_t> epoch{0};
    uint64_t jobEpoch = 0;   // of the field the worker is at (worker-owned)
    std::mutex dmu;
    ~Core() { stopWorker(); }
    // The decoded packets leave on their own thread: the packet callback (demultiplexer, player, recorder) may take its time or wait on a lock
    // without holding up the equaliser and the decoder, which must finish a field every 24.2 ms. ATSC_SYNCCB=1: the callback on the worker.
    struct OutBlk { std::vector<uint8_t> pk; size_t n = 0; double secs = 0; };
    std::thread outT;
    std::mutex om;
    std::condition_variable ocv;
    std::deque<OutBlk> outQ;
    bool stopO = false, outBusy = false;
    std::atomic<uint64_t> packetsDropped{0};
    void startWorker() {
        if (!outT.joinable()) { { std::lock_guard<std::mutex> lk(om); stopO = false; } outT = dect2::namedThread("onair-atscout", [this] { outLoop(); }); }
        if (worker.joinable()) return;
        stopW = false;
        worker = dect2::namedThread("onair-atsc", [this] { workerLoop(); });
    }
    void stopWorker() {
        { std::lock_guard<std::mutex> lk(jm); stopW = true; }
        jcv.notify_all();
        jspace.notify_all();
        if (worker.joinable()) worker.join();
        { std::lock_guard<std::mutex> lk(om); stopO = true; }
        ocv.notify_all();
        if (outT.joinable()) outT.join();
    }
    void outLoop() {
        for (;;) {
            OutBlk b;
            {
                std::unique_lock<std::mutex> lk(om);
                ocv.wait(lk, [&] { return stopO || !outQ.empty(); });
                if (outQ.empty()) return;   // stopping, and everything was delivered
                b = std::move(outQ.front()); outQ.pop_front(); outBusy = true;
            }
            if (cb) cb(b.pk.data(), b.n, b.secs);
            { std::lock_guard<std::mutex> lk(om); outBusy = false; }
            ocv.notify_all();
        }
    }
    void deliver(const uint8_t* pk, size_t n, double secs) {
        static const bool syncCb = getenv("ATSC_SYNCCB") != nullptr;
        if (syncCb) { if (jobEpoch == epoch) cb(pk, n, secs); return; }
        {
            std::unique_lock<std::mutex> lk(om);
            // a file or a test (blocking): wait for the consumer; a radio: about ten seconds may wait, then the oldest go
            if (blocking) ocv.wait(lk, [&] { return outQ.size() < 64 || stopO; });
            if (jobEpoch != epoch) return;
            while (outQ.size() >= 400) { packetsDropped += outQ.front().n; outQ.pop_front(); }
            OutBlk b; b.pk.assign(pk, pk + n * kTsBytes); b.n = n; b.secs = secs;
            outQ.push_back(std::move(b));
        }
        ocv.notify_all();
    }
    void flush() {
        for (int i = 0; i < 4000; i++) {
            bool idle;
            { std::lock_guard<std::mutex> lk(jm); idle = jobs.empty() && !working; }
            if (idle) { std::lock_guard<std::mutex> lk(om); if (outQ.empty() && !outBusy) return; }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    // full: a new channel or rate (everything learnt goes). Otherwise the lock was lost and is being looked for again: the decoder restarts, but
    // the equaliser keeps its taps, so a short fade on a channel with strong echoes does not cost the training from scratch. ATSC_OLDDROP=1:
    // every reset is full (3.9).
    void workerReset(bool full = false) {
        static const bool oldDrop = getenv("ATSC_OLDDROP") != nullptr;
        std::lock_guard<std::mutex> lk(jm);
        jobs.clear();
        if (!decResetReq) decResetFull = full || oldDrop; else decResetFull = decResetFull || full || oldDrop;
        decResetReq = true;
    }
    void workerLoop() {
        DenormalsOff ftz;   // x86: no microcode assists on denormal values (nothing elsewhere)
        for (;;) {
            Job j;
            bool doReset = false, full = false;
            {
                std::unique_lock<std::mutex> lk(jm);
                jcv.wait(lk, [&] { return stopW || !jobs.empty() || decResetReq; });
                if (stopW) return;
                if (decResetReq) { decResetReq = false; doReset = true; full = decResetFull; decResetFull = false; }
                if (!jobs.empty()) { j = std::move(jobs.front()); jobs.pop_front(); working = true; j.behind = jobs.size() >= 2; }
            }
            jspace.notify_all();
            if (doReset) {
                dec.reset();
                cleanFields = 0; havePrev = false;
                tsFlow = 0;
                if (full) { eqLast = Taps(); preD = 0; postD = 0; trackOn = false; trackClean = 0; echo.reset(); echoOn = false; echoMild = 0; echoWait = echoPause = 0; echoPrevF0 = kNoField; snrAvg = 0; dataSnrAvg = 0; segErr = 0; gapPending = false; }
                else gapPending = true;
                echoPrevF0 = kNoField; echoWait = 0;
            }
            if (!j.s.empty()) runJob(j);
            { std::lock_guard<std::mutex> lk(jm); working = false; }
        }
    }
    void decodeField(int64_t startSeg, int fieldParity) {
        if (dbg) fprintf(stderr, "[atsc] queue field at segment %lld (segAbs %llu)\n", (long long)startSeg, (unsigned long long)segAbs);
        DECT2_STAGE("atsc.fieldcopy");
        Job j;
        j.f0 = startSeg * kSegSyms;
        j.parity = fieldParity;
        j.epoch = epoch;
        // far enough back for the field sync of an earlier path, and for the post-echo canceller's recursion to settle before the field starts
        // (three or more echo delays; the buffer keeps two segments, 1664 symbols, before the field)
        j.base = j.f0 - 1600;
        const int64_t end = j.f0 + kFieldSyms + kPreTail;   // the symbols after the field: the pre-echo canceller runs backwards from there
        j.s.resize((size_t)(end - j.base));
        for (size_t k = 0; k < j.s.size(); k++) j.s[k] = rawAt(j.base + (int64_t)k);
        {
            // A radio: up to ten fields (242 ms) may wait while the worker is slow for a moment (another program, a long field). When even that
            // is full, the oldest waiting field goes and the decoder restarts after it, keeping its equaliser. 3.9 dropped all fields after three
            // and started over with no equaliser (ATSC_OLDDROP=1), so a short stall cost a second or more of picture on a channel with echoes.
            static const bool oldDrop = getenv("ATSC_OLDDROP") != nullptr;
            static const size_t qMax = getenv("ATSC_QUEUE") ? (size_t)std::max(1, atoi(getenv("ATSC_QUEUE"))) : 10;
            std::unique_lock<std::mutex> lk(jm);
            if (blocking) jspace.wait(lk, [&] { return jobs.size() < 2 || stopW; });
            if (oldDrop) {
                if (jobs.size() >= 3) { t.fieldsDropped += jobs.size(); jobs.clear(); decResetReq = true; decResetFull = true; t.fieldSyncMisses++; }
            } else if (jobs.size() >= qMax) {
                jobs.pop_front();
                t.fieldsDropped++;
                if (!jobs.empty()) jobs.front().afterGap = true; else j.afterGap = true;
            }
            jobs.push_back(std::move(j));
        }
        jcv.notify_one();
    }

    double snrAvg = 0, dataSnrAvg = 0, segErr = 0;   // worker-owned running averages
    double loadAvg = 0;                              // worker time per field over 24.2 ms, averaged
    bool gapPending = false;                         // the next field follows a gap (worker-owned)
    AtscMhDetector mh;

    // ---- equaliser (worker-owned state)
    // y[t] = sum_k ff[k] r[t + NF - k] + sum_j fb[j] a[t - 1 - j] + bias, with a[] the decided symbols. With B = 0 this is the plain
    // feed-forward equaliser (long, 128 taps, trained on the field sync and the segment syncs: robust for mild channels). With
    // B > 0 it is a decision feedback equaliser (shorter feed-forward part plus B feedback taps) that copes with strong echoes; it is
    // trained on decoded symbols: those of the previous field once decoding has been clean for two fields, or the field's own
    // decisions when a field came out badly.
    static constexpr int kNFf = 24;   // feed-forward taps after the cursor
    struct Taps {
        int NP = 103, B = 0;
        std::vector<float> ff, fb;
        float bias = 0;
        bool ok = false;
        int L() const { return kNFf + NP + 1; }
    };
    Taps eqLast;               // the taps used for the telemetry
    int cleanFields = 0, reuseTick = 0;
    std::vector<float> prevS, prevLv, prevY;
    int64_t prevBase = 0, prevF0 = 0;
    bool havePrev = false;
    double eqSnrNow = 0;
    int preD = 0;   // a pre-echo canceller for an earlier path this many symbols before the strongest is in use
    unsigned farPreTick = 0;
    int postD = 0;   // a post-echo canceller for a later path this many symbols after the strongest is in use
    bool trackOn = false;   // the equaliser follows the channel inside each field (a moving echo was seen)
    int trackClean = 0;
    unsigned farPostTick = 0;

    static float dotf(const float* a, const float* b, int n) {
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
        float32x4_t acc = vdupq_n_f32(0);
        int i = 0;
        for (; i + 4 <= n; i += 4) acc = vfmaq_f32(acc, vld1q_f32(a + i), vld1q_f32(b + i));
        float r = vaddvq_f32(acc);
        for (; i < n; i++) r += a[i] * b[i];
        return r;
#else
        float r = 0;
        for (int i = 0; i < n; i++) r += a[i] * b[i];
        return r;
#endif
    }

    // least squares for the rows in X (N x n, row-major) against tgt; ridge relative to the mean diagonal
    static bool solveLs(const std::vector<float>& X, const std::vector<float>& tgt, int n, double ridge, std::vector<double>& sol) {
        const int N = (int)tgt.size();
        if (N < n) return false;
        std::vector<double> A((size_t)n * n, 0.0);
        sol.assign(n, 0.0);
        {
            std::vector<float> Af((size_t)n * n, 0.f), bf(n, 0.f);
            syrkLowerT(X.data(), N, n, Af.data());
            gemvT(X.data(), N, n, tgt.data(), bf.data());
            for (size_t i = 0; i < Af.size(); i++) A[i] = Af[i];
            for (int i = 0; i < n; i++) sol[i] = bf[i];
        }
        double tr0 = 0;
        for (int i = 0; i < n; i++) tr0 += A[(size_t)i * n + i];
        for (int i = 0; i < n; i++) A[(size_t)i * n + i] += ridge * tr0 / n;
        return solveSpd(A, sol, n);
    }

    static void unpackTaps(const std::vector<double>& sol, Taps& tp) {
        const int L = tp.L();
        tp.ff.assign(L, 0.f); tp.fb.assign(tp.B, 0.f);
        for (int k = 0; k < L; k++) tp.ff[k] = (float)sol[k];
        for (int j = 0; j < tp.B; j++) tp.fb[j] = (float)sol[L + j];
        tp.bias = (float)sol[L + tp.B];
        tp.ok = true;
    }

    // One field's raw samples and the symbols known or decided for it
    struct View {
        const std::vector<float>* s; int64_t base, f0;
        float at(int64_t idx) const { const int64_t k = idx - base; return (k < 0 || k >= (int64_t)s->size()) ? 0.f : (*s)[(size_t)k]; }
    };

    // The earliest path at least 0.4 times as strong as the one the symbol clock follows (the strongest), from the field sync's PN511,
    // in symbols before it; 0: none further than 6 symbols.
    static int earliestPath(const View& v, const float* fsLv, double minRel = 0.4, int minLag = 6) {
        auto corr = [&](int l) { double c = 0; for (int i = 4; i < 515; i++) c += (double)v.at(v.f0 + i + l) * fsLv[i]; return std::fabs(c); };
        const double c0 = std::max({corr(-1), corr(0), corr(1)});
        if (c0 <= 0) return 0;
        for (int l = -kMaxPre; l <= -minLag; l++) {
            const double c = corr(l);
            if (c > minRel * c0 && c >= corr(l - 1) && c >= corr(l + 1)) return -l;
        }
        return 0;
    }

    // A ghost stronger than the direct path: the symbol clock follows the ghost, so the direct path is a long pre-echo D symbols early
    // that a linear equaliser with a few future taps cannot undo (and a decision feedback equaliser on the direct path is unstable, the
    // later path being the stronger). With r = u + sum_j k_j u[n + D + j] (u: the signal of the strongest path and what is after it),
    // u is recovered running backwards in time, stable because the earlier path is the weaker. k comes from a least squares fit of the
    // field sync. The result goes to the usual equalisers.
    static bool cancelPre(const View& v, const float* fsLv, int D, std::vector<float>& u) {
        constexpr int H = 12, M = 6;   // half lengths of the earlier path's kernel and of the strongest path's
        // 1. both paths from the field sync: r[i] = sum m_j s[i + j] + sum c_j s[i + D + j] + bias
        const int i0 = 4 + M, i1 = 728 - D - H - M;   // every symbol used below is a known field sync symbol
        if (i1 - i0 < 200) return false;
        const int n1 = 2 * M + 2 * H + 3;
        std::vector<float> X, tgt;
        for (int i = i0; i < 728 - D - H; i++) {
            const size_t o = X.size(); X.resize(o + n1);
            float* x = &X[o];
            for (int j = -M; j <= M; j++) x[j + M] = fsLv[i + j];
            for (int j = -H; j <= H; j++) x[2 * M + 1 + j + H] = fsLv[i + D + j];
            x[n1 - 1] = 1.f;
            tgt.push_back(v.at(v.f0 + i));
        }
        std::vector<double> sol;
        if (!solveLs(X, tgt, n1, 1e-6, sol)) return false;
        // 2. the strongest path alone (u) where it is known, and the earlier path as a filter of u: r[i] - u[i] = sum k_j u[i + D + j]
        auto uh = [&](int i) { double y = 0; for (int j = -M; j <= M; j++) y += sol[(size_t)(j + M)] * fsLv[i + j]; return (float)y; };
        const int n2 = 2 * H + 1;
        X.clear(); tgt.clear();
        for (int i = i0; i < i1; i++) {
            const size_t o = X.size(); X.resize(o + n2);
            for (int j = -H; j <= H; j++) X[o + (size_t)(j + H)] = uh(i + D + j);
            tgt.push_back(v.at(v.f0 + i) - uh(i) - (float)sol[(size_t)n1 - 1]);
        }
        std::vector<double> kk;
        if (!solveLs(X, tgt, n2, 1e-4, kk)) return false;
        float k[2 * H + 1];
        double e = 0;
        for (int j = 0; j < n2; j++) { k[j] = (float)kk[(size_t)j]; e += (double)k[j] * k[j]; }
        if (!(e < 0.81)) return false;   // the backward recursion needs the earlier path to be the weaker one
        const std::vector<float>& r = *v.s;
        u = r;
        for (int64_t m = (int64_t)u.size() - 1; m >= 0; m--) {
            float acc = 0;
            for (int j = 0; j < n2; j++) {
                const int64_t q = m + D + (j - H);
                if (q < (int64_t)u.size()) acc += k[j] * u[(size_t)q];
            }
            u[(size_t)m] = r[(size_t)m] - acc;
        }
        float pr = 0, pu = 0;   // a kernel that is not minimum phase makes the recursion grow: refuse it
        for (size_t m = 0; m < u.size(); m++) { pr = std::max(pr, std::fabs(r[m])); pu = std::max(pu, std::fabs(u[m])); }
        return std::isfinite(pu) && pu < 4.f * pr;
    }

    // The strongest path between minLag and maxLag symbols after the one the symbol clock follows, at least minRel as strong, from the field
    // sync's PN511; 0: none.
    static int latestPath(const View& v, const float* fsLv, double minRel, int minLag, int maxLag) {
        auto corr = [&](int l) { double c = 0; for (int i = 4; i < 515; i++) c += (double)v.at(v.f0 + i + l) * fsLv[i]; return std::fabs(c); };
        const double c0 = std::max({corr(-1), corr(0), corr(1)});
        if (c0 <= 0) return 0;
        int best = 0;
        double bc = minRel * c0;
        double cm = corr(minLag - 1), cc = corr(minLag);
        for (int l = minLag; l <= maxLag; l++) {
            const double cn = corr(l + 1);
            if (cc > bc && cc >= cm && cc >= cn) { best = l; bc = cc; }
            cm = cc; cc = cn;
        }
        return best;
    }

    // A path D symbols after the strongest, beyond the reach of the decision feedback taps: r = u + sum_j k_j u[n - D + j]. u is recovered
    // running forwards in time (stable while the later path is the weaker), the mirror of cancelPre. k comes from a least squares fit of the
    // field sync, whose symbols D before are known too (the sync itself) for D up to about 510. The result goes to the usual equalisers.
    static bool cancelPost(const View& v, const float* fsLv, int D, std::vector<float>& u) {
        constexpr int H = 12, M = 6;
        const int i0 = D + H, i1 = 728 - M;   // fsLv[i - D + j] and fsLv[i + j] are known field sync symbols for every row
        if (D <= H || i1 - i0 < 200) return false;
        const int n1 = 2 * M + 2 * H + 3;
        std::vector<float> X, tgt;
        for (int i = i0; i < i1; i++) {
            const size_t o = X.size(); X.resize(o + n1);
            float* x = &X[o];
            for (int j = -M; j <= M; j++) x[j + M] = fsLv[i + j];
            for (int j = -H; j <= H; j++) x[2 * M + 1 + j + H] = fsLv[i - D + j];
            x[n1 - 1] = 1.f;
            tgt.push_back(v.at(v.f0 + i));
        }
        std::vector<double> sol;
        if (!solveLs(X, tgt, n1, 1e-6, sol)) return false;
        auto uh = [&](int i) { double y = 0; for (int j = -M; j <= M; j++) y += sol[(size_t)(j + M)] * fsLv[i + j]; return (float)y; };
        const int n2 = 2 * H + 1;
        X.clear(); tgt.clear();
        for (int i = i0 + H; i < i1; i++) {   // uh(i - D + j) needs i - D + j - M >= 0
            const size_t o = X.size(); X.resize(o + n2);
            for (int j = -H; j <= H; j++) X[o + (size_t)(j + H)] = uh(i - D + j);
            tgt.push_back(v.at(v.f0 + i) - uh(i) - (float)sol[(size_t)n1 - 1]);
        }
        std::vector<double> kk;
        if (!solveLs(X, tgt, n2, 1e-4, kk)) return false;
        float k[2 * H + 1];
        double e = 0;
        for (int j = 0; j < n2; j++) { k[j] = (float)kk[(size_t)j]; e += (double)k[j] * k[j]; }
        if (!(e < 0.81) || e < 0.0025) return false;   // the recursion needs the later path weaker; under -26 dB it is not worth it
        const std::vector<float>& r = *v.s;
        u = r;
        const int64_t N = (int64_t)u.size();
        for (int64_t m = 0; m < N; m++) {
            float acc = 0;
            for (int j = 0; j < n2; j++) {
                const int64_t q = m - D + (j - H);
                if (q >= 0) acc += k[j] * u[(size_t)q];
            }
            u[(size_t)m] = r[(size_t)m] - acc;
        }
        float pr = 0, pu = 0;
        for (size_t m = 0; m < u.size(); m++) { pr = std::max(pr, std::fabs(r[m])); pu = std::max(pu, std::fabs(u[m])); }
        return std::isfinite(pu) && pu < 4.f * pr;
    }

    // Plain feed-forward taps from the field sync and the segment syncs
    bool trainFF(const View& v, const float* fsLv, Taps& tp) {
        tp.NP = 103; tp.B = 0;
        const int n = tp.L() + 1;
        std::vector<float> X, tgt;
        X.reserve((size_t)2000 * n);
        auto row = [&](int64_t t, float target) {
            const size_t o = X.size(); X.resize(o + n);
            float* x = &X[o];
            for (int k = 0; k < tp.L(); k++) x[k] = v.at(t + kNFf - k);
            x[n - 1] = 1.f;
            tgt.push_back(target);
        };
        for (int i = 0; i < 728; i++) row(v.f0 + i, fsLv[i]);
        static const float sy[4] = {5, -5, -5, 5};
        for (int sg = 1; sg < kFieldSegs; sg++) for (int j = 0; j < 4; j++) row(v.f0 + (int64_t)sg * kSegSyms + j, sy[j]);
        std::vector<double> sol;
        if (!solveLs(X, tgt, n, 2e-5, sol)) return false;
        unpackTaps(sol, tp);
        return true;
    }

    // Decision feedback taps: feed-forward 65 + feedback 128. `dataRows` lists positions p (inside the field, >= 832 + B) used with the
    // symbol levels lvl[] (full field) and the soft values y[] to skip rows where decision and reception disagree.
    bool trainDFE(const View& v, const View& dv, const float* fsLv, const std::vector<float>& lvl, const std::vector<float>& y, double ridge, Taps& tp) {
        tp.NP = 40; tp.B = 128;
        const int L = tp.L(), B = tp.B, n = L + B + 1;
        std::vector<float> X, tgt;
        X.reserve((size_t)6000 * n);
        for (int i = B; i < 728; i++) {   // field sync: the past symbols are known too
            const size_t o = X.size(); X.resize(o + n);
            float* x = &X[o];
            for (int k = 0; k < L; k++) x[k] = v.at(v.f0 + i + kNFf - k);
            for (int j = 0; j < B; j++) x[L + j] = fsLv[i - 1 - j];
            x[n - 1] = 1.f;
            tgt.push_back(fsLv[i]);
        }
        const int first = kSegSyms + B, last = kFieldSyms - 1;
        const int step = std::max(1, (last - first) / 5000);
        for (int p = first; p <= last && !lvl.empty(); p += step) {
            if (std::fabs(y[(size_t)p] - lvl[(size_t)p]) > 1.0f) continue;
            const size_t o = X.size(); X.resize(o + n);
            float* x = &X[o];
            for (int k = 0; k < L; k++) x[k] = dv.at(dv.f0 + p + kNFf - k);   // the field the decisions belong to
            for (int j = 0; j < B; j++) x[L + j] = lvl[(size_t)(p - 1 - j)];
            x[n - 1] = 1.f;
            tgt.push_back(lvl[(size_t)p]);
        }
        std::vector<double> sol;
        if (!solveLs(X, tgt, n, ridge, sol)) return false;
        unpackTaps(sol, tp);
        return true;
    }

    // Equalises a whole field. `hist` (optional, B levels, oldest first) is the end of the previous field. Fills lv (soft values) and
    // hv (decisions, with B entries of history in front). Returns the SNR measured on the known field sync symbols.
    double equalize(const View& v, const float* fsLv, const Taps& tp, const float* hist, std::vector<float>& lv, std::vector<float>& hv) {
        const int L = tp.L(), B = tp.B;
        static const float syncLv[4] = {5, -5, -5, 5};
        lv.assign((size_t)kFieldSyms, 0.f);
        hv.assign((size_t)kFieldSyms + B, 0.f);
        if (hist && B) for (int j = 0; j < B; j++) hv[(size_t)j] = hist[j];
        DECT2_STAGE_VAR(stFf, "atsc.eq.ff");
        std::vector<float> xr((size_t)kFieldSyms + L - 1), wr(L), ffo((size_t)kFieldSyms);
        for (int k = 0; k < L; k++) wr[k] = tp.ff[L - 1 - k];
        const int64_t first = v.f0 + kNFf - (L - 1);
        for (size_t k = 0; k < xr.size(); k++) xr[k] = v.at(first + (int64_t)k);
#if defined(DECT2_X86_DISPATCH)
        if (cpuHasAvx2()) corrAvx2(xr.data(), wr.data(), ffo.data(), kFieldSyms, L);
        else
#endif
        convCorr(xr.data(), wr.data(), ffo.data(), 1, kFieldSyms, L);
        stFf.stop();
        DECT2_STAGE("atsc.eq.dfe");
        // The feedback part in transposed form: every decision is added, weighted by the feedback taps, to the accumulators of the next B
        // outputs (independent vector updates), so that the chain from one decision to the next is short. Four decisions per pass over the
        // accumulators: inside the group each output gets the terms of the decisions before it in the group directly, and the pass then adds
        // all four through the taps shifted by 3, 2, 1 and 0 (fbs), a quarter of the stores to the accumulators (the limit of the one-decision
        // pass: 32 vector stores per symbol).
        constexpr int kG = 4;
        static_assert(kFieldSyms % kG == 0, "whole groups");
        std::vector<float> fbAcc, fbs;
        if (B) {
            fbAcc.assign((size_t)kFieldSyms + B + kG, 0.f);
            if (hist) for (int j = 0; j < B; j++)   // decisions before the field start: decision j (oldest first) reaches output i = j + B - 1 - m ... via tap fb[m]
                for (int m = 0; m < B; m++) { const int i = j + 1 + m - B; if (i >= 0 && i < B) fbAcc[(size_t)i] += tp.fb[m] * hist[j]; }
            fbs.assign((size_t)kG * B, 0.f);   // row k: fb[m + k] (zero past the end)
            for (int k = 0; k < kG; k++) for (int m = 0; m + k < B; m++) fbs[(size_t)k * B + m] = tp.fb[(size_t)(m + k)];
        }
        const float* fbt = tp.fb.data();
#if defined(DECT2_X86_DISPATCH)
        const bool avx2 = cpuHasAvx2();
#endif
        double mse = 0; int nm = 0;
        auto decide = [&](int i, float y) {
            float dec;
            if (i < 728) dec = fsLv[i];
            else if (i % kSegSyms < 4) dec = syncLv[i % kSegSyms];
            else dec = quant8(y);
            if (i >= std::max(B, 8) && i < 728) { const double e = y - fsLv[i]; mse += e * e; nm++; }
            lv[(size_t)i] = y;
            hv[(size_t)B + i] = dec;
            return dec;
        };
        if (!B) for (int i = 0; i < kFieldSyms; i++) decide(i, ffo[(size_t)i] + tp.bias);
#if defined(DECT2_X86_DISPATCH)
        else if (avx2) dfeFieldAvx2(ffo.data(), tp.bias, fbAcc.data(), fbs.data(), fbt, B, fsLv, lv.data(), hv.data() + B, mse, nm);
#endif
        else
            for (int i = 0; i < kFieldSyms; i += kG) {
                const float* c = &fbAcc[(size_t)i];
                const float b0 = ffo[(size_t)i] + tp.bias, b1 = ffo[(size_t)i + 1] + tp.bias, b2 = ffo[(size_t)i + 2] + tp.bias, b3 = ffo[(size_t)i + 3] + tp.bias;
                const float d0 = decide(i, b0 + c[0]);
                const float d1 = decide(i + 1, b1 + c[1] + d0 * fbt[0]);
                const float d2 = decide(i + 2, b2 + c[2] + d0 * fbt[1] + d1 * fbt[0]);
                const float d3 = decide(i + 3, b3 + c[3] + d0 * fbt[2] + d1 * fbt[1] + d2 * fbt[0]);
                // outputs i + 4 + m: decision i + j reaches them through tap m + 3 - j
                float* __restrict a = &fbAcc[(size_t)i + kG];
                const float* __restrict f0 = &fbs[0];
                const float* __restrict f1 = &fbs[(size_t)B];
                const float* __restrict f2 = &fbs[(size_t)2 * B];
                const float* __restrict f3 = &fbs[(size_t)3 * B];
                for (int m = 0; m < B; m++) a[m] += (d3 * f0[m] + d2 * f1[m]) + (d1 * f2[m] + d0 * f3[m]);
            }
        mse /= std::max(1, nm);
        return 10.0 * std::log10(25.0 / std::max(mse, 1e-6));
    }

    // equalize() with taps that follow a channel changing inside the field (a moving echo: A/74 R.1 and R2 turn a path at up to 5 Hz, half a
    // radian over one field). After every segment the feed-forward and feedback taps and the bias take a normalised LMS step from that
    // segment's errors against the decisions (every fourth symbol: the steps average over about twenty segments, 1.8 ms). Portable code, one
    // segment at a time; used only while the channel needs it. `tpOut`: the taps at the end of the field.
    double equalizeTrack(const View& v, const float* fsLv, const Taps& tp0, const float* hist, std::vector<float>& lv, std::vector<float>& hv, Taps& tpOut) {
        Taps tp = tp0;
        const int L = tp.L(), B = tp.B;
        static const float syncLv[4] = {5, -5, -5, 5};
        lv.assign((size_t)kFieldSyms, 0.f);
        hv.assign((size_t)kFieldSyms + B, 0.f);
        if (hist && B) for (int j = 0; j < B; j++) hv[(size_t)j] = hist[j];
        std::vector<float> xr((size_t)kFieldSyms + L - 1), wr(L), ffo((size_t)kFieldSyms);
        for (int k = 0; k < L; k++) wr[k] = tp.ff[L - 1 - k];
        const int64_t first = v.f0 + kNFf - (L - 1);
        for (size_t k = 0; k < xr.size(); k++) xr[k] = v.at(first + (int64_t)k);
        double px = 0; size_t npx = 0;
        for (size_t k = 0; k < xr.size(); k += 7) { px += (double)xr[k] * xr[k]; npx++; }
        px /= (double)std::max<size_t>(1, npx);
        static const double muS = getenv("ATSC_TRACKMU") ? atof(getenv("ATSC_TRACKMU")) : 0.04;
        const float mu = (float)(muS / std::max(1e-6, L * px + B * 21.0));
        constexpr int kG = 4;
        std::vector<float> fbAcc, fbs;
        if (B) {
            fbAcc.assign((size_t)kFieldSyms + B + kG, 0.f);
            if (hist) for (int j = 0; j < B; j++)
                for (int m = 0; m < B; m++) { const int i = j + 1 + m - B; if (i >= 0 && i < B) fbAcc[(size_t)i] += tp.fb[m] * hist[j]; }
            fbs.assign((size_t)kG * B, 0.f);
        }
        auto rows = [&]() { for (int k = 0; k < kG; k++) for (int m = 0; m < B; m++) fbs[(size_t)k * B + m] = m + k < B ? tp.fb[(size_t)(m + k)] : 0.f; };
        if (B) rows();
        double mse = 0; int nm = 0;
        auto decide = [&](int i, float y) {
            float dec;
            if (i < 728) dec = fsLv[i];
            else if (i % kSegSyms < 4) dec = syncLv[i % kSegSyms];
            else dec = quant8(y);
            if (i >= std::max(B, 8) && i < 728) { const double e = y - fsLv[i]; mse += e * e; nm++; }
            lv[(size_t)i] = y;
            hv[(size_t)B + i] = dec;
            return dec;
        };
        std::vector<float> gw(L), gf(B);
        for (int sg = 0; sg < kFieldSegs; sg++) {
            const int i0 = sg * kSegSyms;
            convCorr(&xr[(size_t)i0], wr.data(), &ffo[(size_t)i0], 1, kSegSyms, L);
            const float* fbt = tp.fb.data();
            for (int i = i0; i < i0 + kSegSyms; i += kG) {
                const float b0 = ffo[(size_t)i] + tp.bias, b1 = ffo[(size_t)i + 1] + tp.bias, b2 = ffo[(size_t)i + 2] + tp.bias, b3 = ffo[(size_t)i + 3] + tp.bias;
                if (!B) { decide(i, b0); decide(i + 1, b1); decide(i + 2, b2); decide(i + 3, b3); continue; }
                const float* c = &fbAcc[(size_t)i];
                const float d0 = decide(i, b0 + c[0]);
                const float d1 = decide(i + 1, b1 + c[1] + d0 * fbt[0]);
                const float d2 = decide(i + 2, b2 + c[2] + d0 * fbt[1] + d1 * fbt[0]);
                const float d3 = decide(i + 3, b3 + c[3] + d0 * fbt[2] + d1 * fbt[1] + d2 * fbt[0]);
                float* a = &fbAcc[(size_t)i + kG];
                const float* f0 = &fbs[0];
                const float* f1 = &fbs[(size_t)B];
                const float* f2 = &fbs[(size_t)2 * B];
                const float* f3 = &fbs[(size_t)3 * B];
                for (int m = 0; m < B; m++) a[m] += (d3 * f0[m] + d2 * f1[m]) + (d1 * f2[m] + d0 * f3[m]);
            }
            // the LMS step from this segment (every fourth symbol, a different phase each segment)
            std::fill(gw.begin(), gw.end(), 0.f);
            std::fill(gf.begin(), gf.end(), 0.f);
            double gb = 0; int ng = 0;
            for (int t = i0 + (sg & 3); t < i0 + kSegSyms; t += 4) {
                const float e = lv[(size_t)t] - hv[(size_t)B + t];
                if (!(std::fabs(e) < 3.f)) continue;   // a wild sample (a burst): no step from it
                const float* xx = &xr[(size_t)t];
                for (int k = 0; k < L; k++) gw[k] += e * xx[k];
                const float* hh = &hv[(size_t)t];   // hv[B + t - 1 - m] for m = 0 .. B-1 is hh[B - 1 - m]
                for (int m = 0; m < B; m++) gf[m] += e * hh[B - 1 - m];
                gb += e; ng++;
            }
            if (!ng) continue;
            for (int k = 0; k < L; k++) wr[k] -= mu * gw[k];
            for (int m = 0; m < B; m++) tp.fb[(size_t)m] -= mu * gf[m];
            tp.bias -= (float)(0.04 * gb / ng);
            if (B) rows();
        }
        for (int k = 0; k < L; k++) tp.ff[L - 1 - k] = wr[k];
        tpOut = tp;
        mse /= std::max(1, nm);
        return 10.0 * std::log10(25.0 / std::max(mse, 1e-6));
    }

    // the symbol levels of a decoded field: known field sync, known segment syncs, trellis path elsewhere
    void levelsFromPath(const float* fsLv, const std::vector<uint8_t>& psym, const std::vector<float>& hvDec, int B, std::vector<float>& out) {
        static const float syncLv[4] = {5, -5, -5, 5};
        out.assign((size_t)kFieldSyms, 0.f);
        for (int i = 0; i < kSegSyms; i++) out[(size_t)i] = i < 728 ? fsLv[i] : hvDec[(size_t)B + i];
        for (int i = kSegSyms; i < kFieldSyms; i++) out[(size_t)i] = (i % kSegSyms < 4) ? syncLv[i % kSegSyms] : levelOf(psym[(size_t)i]);
    }

    // ---- heavy echoes (atsc_echo.h): takes over when the equalisers above lose a tenth of the segments or more, or do not fit at all
    EchoEqualizer echo;
    bool echoOn = false;        // the fields go straight to it
    static constexpr int kEchoLost = 3;
    int echoLost = 0;           // fields in a row without a good packet
    int echoMild = 0;           // clean fields in a row on a channel the usual equalisers can do as well
    int echoWait = 0, echoPause = 0;   // fields until the next try, the pause after a try that did not help
    std::vector<float> echoPrev;   // the decided levels of the last field, when that was the one just before
    static constexpr int64_t kNoField = -(int64_t(1) << 40);   // far from every field, and a difference with it does not overflow
    int64_t echoPrevF0 = kNoField, echoSeenF0 = kNoField;

    // Decodes the field with it, from the decoder state `start`. Delivers the field and returns true when that is better than `rival` (the result of
    // the usual equalisers, null: none).
    bool runEcho(const Job& job, const float* fsLv, const FieldDecoder& start, const FieldStats* rival, double tD0) {
        DECT2_STAGE("atsc.echo");
        const int64_t f0 = job.f0;
        uint8_t prev12[12] = {}, nx[kSegSyms];
        fieldSyncSymbols(job.parity != 2, prev12, nx);
        float fsNext[kSegSyms];
        for (int i = 0; i < kSegSyms; i++) fsNext[i] = levelOf(nx[i]);
        const float* x = &job.s[(size_t)(f0 - job.base - EchoEqualizer::kHead)];
        const float* prev = (int64_t)echoPrev.size() == kFieldSyms && f0 - echoPrevF0 == kFieldSyms ? &echoPrev[(size_t)(kFieldSyms - EchoEqualizer::kHead)] : nullptr;
        const bool fresh = !echo.valid();
        if (fresh) { if (f0 - echoSeenF0 != kFieldSyms) echo.forget(); echoSeenF0 = f0; }
        std::vector<float> lv, a, best, bestA;
        std::vector<uint8_t> out((size_t)kDataSegs * kTsBytes), psym((size_t)kFieldSyms, 0), bestOut;
        FieldStats bestSt;
        FieldDecoder bestDec;
        int bestNp = 0;
        double bestMse = 1e9;
        // up to four passes over a field that keeps damaged segments: the first field of a channel gets a second feedback pass (its response came from the
        // sync symbols alone), the others cancel the echoes with the symbols of the pass before
        const int passes = fresh ? 12 : job.behind ? 1 : 3;
        int polish = fresh ? 11 : 0;   // the feedback pass is repeated up to this one, while the noise it leaves keeps falling
        double last = 1e9;
        for (int k = 0; k < passes; k++) {
            if (k == 0) echo.run(x, fsLv, fsNext, prev, lv, a);
            else if (k <= polish) echo.again(lv, a);
            else echo.cancelPass(a, lv);
            FieldDecoder d = start;
            FieldStats st;
            const int np = d.decode(lv.data(), out.data(), &st, psym.data());
            std::vector<float> dl;
            levelsFromPath(fsLv, psym, a, 0, dl);
            double mse = 0;
            for (int i = kSegSyms; i < kFieldSyms; i++) mse += (lv[(size_t)i] - dl[(size_t)i]) * (lv[(size_t)i] - dl[(size_t)i]);
            mse /= kFieldSyms - kSegSyms;
            if (!std::isfinite(mse) || !(mse < 6.0)) { if (k == 0) bestSt.segments = bestSt.rsFailed = kDataSegs; if (fresh && k < 2) continue; break; }
            if (dbg) fprintf(stderr, "[atsc] echo equaliser, field start %lld pass %d: noise %.2f, distance %.2f, RS clean %d corr %d fail %d\n", (long long)(f0 / kSegSyms), k, echo.sigma2(), mse, st.rsClean, st.rsCorrected, st.rsFailed);
            if (k == 0 || st.rsFailed < bestSt.rsFailed || (st.rsFailed == bestSt.rsFailed && mse < bestMse)) { bestSt = st; bestDec = d; bestNp = np; bestMse = mse; best = lv; bestA = dl; bestOut = out; }
            if (k < polish) { if (echo.sigma2() > 0.97 * last || st.rsFailed * 4 < st.segments) polish = k; last = echo.sigma2(); }
            else if (k >= polish + 2) break;
            a = dl;
            if (st.rsFailed == 0) break;
        }
        // The trellis finds a path close to anything, so the distance alone would keep a response that fits nothing for ever (one learnt in a lock that did
        // not last, on another place of the symbol clock): fields without one good packet end it, the third in a row or the first after a gap.
        echoLost = bestSt.rsFailed >= bestSt.segments ? echoLost + 1 : 0;
        const bool good = std::isfinite(bestMse) && (bestSt.rsFailed * 2 < bestSt.segments || (bestMse < 0.9 && echoLost < kEchoLost));
        echo.finish(good);
        if (rival ? bestSt.rsFailed >= rival->rsFailed : !good) { echoPrevF0 = kNoField; return false; }
        dec = bestDec;
        echoPrev = bestA; echoPrevF0 = f0;
        prevS = job.s; prevBase = job.base; prevF0 = f0; prevY = best; prevLv = bestA; havePrev = true;
        cleanFields = bestMse < 1.6 ? cleanFields + 1 : 0;
        const double snr = 10.0 * std::log10(21.0 / std::max(bestMse, 1e-6));
        snrAvg = snrAvg == 0 || !echoOn ? snr : snrAvg + 0.3 * (snr - snrAvg);
        dataSnrAvg = snrAvg;
        eqSnrNow = snr;
        segErr += 0.3 * ((double)bestSt.rsFailed / std::max(1, bestSt.segments) - segErr);
        if (levelTap) levelTap(best);
        if (bestNp > 0 && cb) { mh.feed(bestOut.data(), (size_t)bestNp); deliver(bestOut.data(), (size_t)bestNp, (double)bestNp * 0.0000774); if (jobEpoch == epoch) tsFlow = 6; }
        // back to the usual equalisers when all echoes together are 15 dB down
        if (bestSt.rsFailed == 0 && echo.mild()) echoMild++; else echoMild = 0;
        std::lock_guard<std::mutex> lk(dmu);
        if (jobEpoch != epoch) return true;
        decOut.fields++;
        decOut.rsClean += bestSt.rsClean; decOut.rsCorrected += bestSt.rsCorrected; decOut.rsFailed += bestSt.rsFailed; decOut.segments += bestSt.segments;
        decOut.snr = snrAvg; decOut.dataSnr = dataSnrAvg; decOut.segErr = segErr;
        decOut.eqTrained = true;
        decOut.mh = mh.status();
        decOut.taps = echo.response();
        decOut.levels.clear();
        for (int i = kSegSyms; i < kFieldSyms; i++) if (i % kSegSyms >= 4 && (i * 2654435761u >> 7) % 128 == 0) decOut.levels.push_back(best[(size_t)i]);
        loadAvg += 0.05 * ((now() - tD0) / (kFieldSyms / kSymbolRate) - loadAvg);
        decOut.load = loadAvg;
        decOut.seq++;
        return true;
    }
    // a field it does not try still adds to the measurement of the response it will start from
    bool echoDue(const Job& job, const float* fsLv) {
        if (echoWait <= 0) return true;
        echoWait--;
        uint8_t prev12[12] = {}, nx[kSegSyms];
        fieldSyncSymbols(job.parity != 2, prev12, nx);
        float fsNext[kSegSyms];
        for (int i = 0; i < kSegSyms; i++) fsNext[i] = levelOf(nx[i]);
        if (job.f0 - echoSeenF0 != kFieldSyms) echo.forget();
        echoSeenF0 = job.f0;
        echo.listen(&job.s[(size_t)(job.f0 - job.base - EchoEqualizer::kHead)], fsLv, fsNext);
        return false;
    }
    void echoResult(bool won) {
        if (won) { echoOn = true; echoMild = 0; echoPause = 0; }
        else { echoOn = false; echoWait = echoPause; echoPause = std::min(16, std::max(1, echoPause * 2)); }   // a signal nothing can decode: rarely tried again
    }

    void runJob(const Job& job) {
        jobEpoch = job.epoch;
        const double tD0 = now();
        struct Timer { double& acc; double t0; ~Timer() { acc += now() - t0; } } timer{tDec, tD0};
        const int64_t f0 = job.f0;
        View view{&job.s, job.base, f0};
        std::vector<float> uPre;   // the field with the pre-echo removed
        uint8_t prev12[12] = {};
        uint8_t fsSym[kSegSyms];
        fieldSyncSymbols(job.parity == 2, prev12, fsSym);
        float fsLv[kSegSyms];
        for (int i = 0; i < kSegSyms; i++) fsLv[i] = levelOf(fsSym[i]);
        static const bool noEcho = getenv("ATSC_NOECHO") != nullptr || getenv("ATSC_OLDDROP") != nullptr;   // test: without the heavy echo equaliser
        if (echoOn) {
            if (job.afterGap || gapPending) { gapPending = false; dec.reset(); havePrev = false; cleanFields = 0; echoLost = kEchoLost - 1; }
            if (runEcho(job, fsLv, dec, nullptr, tD0)) { if (echoMild >= 400) { echoOn = false; echoMild = 0; eqLast.ok = false; } return; }
            echoResult(false); echoWait = 0;
        }
        DECT2_STAGE_VAR(stFit, "atsc.eq.fit");
        bool preOn = false;
        if (preD > 0 && cancelPre(view, fsLv, preD, uPre)) { view.s = &uPre; preOn = true; }
        std::vector<float> uPost;   // and with a far post-echo removed
        if (postD > 0) { if (cancelPost(view, fsLv, postD, uPost)) view.s = &uPost; else postD = 0; }
        const double tM0 = now();
        static const bool noDfe = getenv("ATSC_NODFE") != nullptr;   // test: the plain equaliser only
        static const bool noShed = getenv("ATSC_OLDDROP") != nullptr;
        // after a gap (dropped fields, a lost and found lock) the decoder starts afresh and the field before is not this one's neighbour, but the
        // channel is still the one the last taps were solved for: they are tried first (the usual fallbacks follow when they no longer fit)
        const bool afterGap = job.afterGap || gapPending;
        gapPending = false;
        if (afterGap) { dec.reset(); havePrev = false; cleanFields = 0; }
        // the worker is behind (two or more fields waiting): optional work is left out until it has caught up, so that it does not have to drop fields
        const bool shed = job.behind && !noShed;
        const bool usePrev = havePrev && cleanFields >= 2 && !noDfe;
        Taps tp;
        bool trained;
        std::vector<float> lv, hv;
        double snr = 0;
        if (usePrev) {
            const View pview{&prevS, prevBase, prevF0};
            // A channel that has been decoding cleanly for a while changes slowly: the decision feedback taps are solved afresh every fourth field
            // only (a 190-unknown least squares over thousands of rows: the largest cost of the receiver), the fields between use the last ones.
            // Any trouble (equaliser SNR under 9 dB, damaged packets) clears cleanFields and the next field solves again. A worker that is behind
            // reuses the last taps of any channel that decoded well, and solves every second field.
            if (cleanFields >= 6 && (++reuseTick & 3) != 0 && eqLast.ok && eqLast.B > 0 && snrAvg >= 20.0) { tp = eqLast; trained = true; }
            else if (shed && (reuseTick++ & 1) && eqLast.ok && eqLast.B > 0) { tp = eqLast; trained = true; }
            else { reuseTick = 0; trained = trainDFE(view, pview, fsLv, prevLv, prevY, 1e-5, tp); }
            if (!trained) trained = trainFF(view, fsLv, tp);
        } else if (afterGap && eqLast.ok && !noShed) { tp = eqLast; trained = true; }
        else trained = trainFF(view, fsLv, tp);
        tLs += now() - tM0;
        stFit.stop();
        DECT2_STAGE_VAR(stEq, "atsc.eq.filter");
        const double tM1 = now();
        static const bool noTrack = getenv("ATSC_OLDDROP") != nullptr || getenv("ATSC_NOTRACK") != nullptr;
        bool trackedNow = false;
        if (trained) {
            const float* h0 = (usePrev && tp.B) ? &prevLv[(size_t)(kFieldSyms - tp.B)] : nullptr;
            if (trackOn && !noTrack && !shed) { Taps te; snr = equalizeTrack(view, fsLv, tp, h0, lv, hv, te); trackedNow = true; }
            else snr = equalize(view, fsLv, tp, h0, lv, hv);
        }
        if (!trained || snr < 9.0) {   // the plain equaliser does not fit: try the decision feedback one on the sync symbols alone (strong echoes)
            Taps tf;
            const std::vector<float> none;
            if (trainDFE(view, view, fsLv, none, none, 1e-3, tf)) {
                std::vector<float> lv2, hv2;
                const double s2 = equalize(view, fsLv, tf, nullptr, lv2, hv2);
                if (!trained || s2 > snr) { tp = tf; lv = std::move(lv2); hv = std::move(hv2); snr = s2; trained = true; }
            }
        }
        // Is the strongest path not the first one? Always when nothing fits; also when the fit is poor (under 16 dB) and the field sync shows an
        // earlier path of -14 dB or more beyond the reach of the feed-forward taps (it would leave its own strength as noise). That second look
        // is cheap (a correlation) and runs at most every eighth field while it does not help.
        static const bool noFarPre = getenv("ATSC_OLDDROP") != nullptr || getenv("ATSC_NOFARPRE") != nullptr;
        int pre = 0;
        const View orig{&job.s, job.base, f0};
        if (!trained || snr < 9.0) pre = earliestPath(orig, fsLv);
        else if (!noFarPre && !shed && preD == 0 && snr < 16.0 && (farPreTick++ & 7) == 0) pre = earliestPath(orig, fsLv, 0.2, kNFf + 2);
        if (pre > 0) {
            std::vector<float> u2;
            if (pre > 0 && cancelPre(orig, fsLv, pre, u2)) {
                const View v2{&u2, job.base, f0};
                Taps t2;
                std::vector<float> lv2, hv2;
                if (trainFF(v2, fsLv, t2)) {
                    const double s2 = equalize(v2, fsLv, t2, nullptr, lv2, hv2);
                    if (dbg) fprintf(stderr, "[atsc] earlier path %d symbols before the strongest: equaliser SNR %.1f dB after the pre-echo canceller\n", pre, s2);
                    if (!trained || s2 > snr) {
                        tp = t2; lv = std::move(lv2); hv = std::move(hv2); snr = s2; trained = true;
                        preD = pre; uPre = std::move(u2); view.s = &uPre; preOn = true; havePrev = false; cleanFields = 0; farPreTick = 0;
                    }
                }
            }
        }
        // A path later than the decision feedback taps reach (A/74: up to +40 us) leaves its strength as noise: when the fit is under 18 dB,
        // every eighth field (at most) the field sync is searched for one of -14 dB or more, and its canceller is kept if it helps.
        static const bool noFarPost = getenv("ATSC_OLDDROP") != nullptr || getenv("ATSC_NOFARPOST") != nullptr;
        if (!noFarPost && !shed && postD == 0 && (!trained || snr < 18.0) && (farPostTick++ & 7) == 0) {
            const int post = latestPath(view, fsLv, 0.2, kPostMin, kMaxPost);
            std::vector<float> u3;
            if (post > 0 && cancelPost(view, fsLv, post, u3)) {
                const View v3{&u3, job.base, f0};
                Taps best;
                std::vector<float> lvb, hvb;
                double sb = -1e9;
                Taps t3;
                std::vector<float> lv3, hv3;
                if (trainFF(v3, fsLv, t3)) { const double s3 = equalize(v3, fsLv, t3, nullptr, lv3, hv3); if (s3 > sb) { sb = s3; best = t3; lvb = std::move(lv3); hvb = std::move(hv3); } }
                const std::vector<float> none;
                if (trainDFE(v3, v3, fsLv, none, none, 1e-3, t3)) { const double s3 = equalize(v3, fsLv, t3, nullptr, lv3, hv3); if (s3 > sb) { sb = s3; best = t3; lvb = std::move(lv3); hvb = std::move(hv3); } }
                if (dbg) fprintf(stderr, "[atsc] later path %d symbols after the strongest: equaliser SNR %.1f dB after the post-echo canceller (was %.1f)\n", post, sb, snr);
                if (best.ok && (!trained || sb > snr + 0.5)) {
                    tp = best; lv = std::move(lvb); hv = std::move(hvb); snr = sb; trained = true;
                    postD = post; uPost = std::move(u3); view.s = &uPost; havePrev = false; cleanFields = 0; farPostTick = 0;
                }
            }
        }
        if (!preOn && trained && snr >= 9.0) preD = 0;
        eqSnrNow = snr;
        snrAvg = snrAvg == 0 ? snr : snrAvg + 0.3 * (snr - snrAvg);
        std::vector<float> levelsOut;
        auto measureData = [&]() {
            levelsOut.clear();
            double dd = 0; int cnt = 0;
#if defined(DECT2_X86_DISPATCH)
            if (cpuHasAvx2()) {
                // the sampled levels for the display: the same positions as below, listed once
                static const std::vector<int> pick = [] {
                    std::vector<int> v;
                    for (int i = kSegSyms; i < kFieldSyms; i++) if (i % kSegSyms >= 4 && (i * 2654435761u >> 7) % 128 == 0) v.push_back(i);
                    return v;
                }();
                for (int i : pick) levelsOut.push_back(lv[(size_t)i]);
                dd = dataDistAvx2(lv.data());
                cnt = (kFieldSegs - 1) * (kSegSyms - 4);
            } else
#endif
            for (int i = kSegSyms; i < kFieldSyms; i++) {
                if (i % kSegSyms < 4) continue;
                const float vv = lv[(size_t)i];
                const float nearest = quant8(vv);
                dd += (vv - nearest) * (vv - nearest); cnt++;
                if ((i * 2654435761u >> 7) % 128 == 0) levelsOut.push_back(vv);
            }
            dd /= std::max(1, cnt);
            const double dsnr = 10.0 * std::log10(21.0 / std::max(dd, 1e-6));
            dataSnrAvg = dataSnrAvg == 0 ? dsnr : dataSnrAvg + 0.3 * (dsnr - dataSnrAvg);
        };
        if (trained) measureData();
        auto publishDec = [&](bool ok, const FieldStats* st) {
            std::lock_guard<std::mutex> lk(dmu);
            if (jobEpoch != epoch) return;
            decOut.fields++;
            if (st) { decOut.rsClean += st->rsClean; decOut.rsCorrected += st->rsCorrected; decOut.rsFailed += st->rsFailed; decOut.segments += st->segments; }
            decOut.snr = snrAvg; decOut.dataSnr = dataSnrAvg; decOut.segErr = segErr;
            decOut.eqTrained = ok;
            decOut.mh = mh.status();
            decOut.taps = eqLast.ff;
            decOut.levels = levelsOut;
            loadAvg += 0.05 * ((now() - tD0) / (kFieldSyms / kSymbolRate) - loadAvg);
            decOut.load = loadAvg;
            decOut.seq++;
        };
        if (!trained || !(snr >= 9.0)) {   // no usable channel estimate: do not feed the decoder garbage
            if (dbg) fprintf(stderr, "[atsc] field start %lld: equaliser SNR %.1f dB (solved %d), not decoded\n", (long long)(f0 / kSegSyms), snr, (int)trained);
            dec.reset();
            if (!noEcho && echoDue(job, fsLv)) { const bool won = runEcho(job, fsLv, dec, nullptr, tD0); echoResult(won); if (won) return; }
            tsFlow = 0;
            cleanFields = 0; havePrev = false;
            publishDec(false, nullptr);
            return;
        }
        eqLast = tp;
        tEq += now() - tM1;
        stEq.stop();
        const double tM2 = now();
        DECT2_STAGE_VAR(stRetry, "atsc.decode.other");   // the copies and the second try; the trellis and RS inside count as their own stages
        FieldDecoder backup = dec;      // for the second try below
        FieldStats st;
        std::vector<uint8_t> out((size_t)kDataSegs * kTsBytes), psym((size_t)kFieldSyms, 0);
        auto scaled = [&](const std::vector<float>& v) { std::vector<float> r(v); if (gainCorr != 1.0) for (auto& x : r) x = (float)(x * gainCorr); return r; };
        const std::vector<float> lvd = scaled(lv);
        int np = dec.decode(lvd.data(), out.data(), &st, psym.data());
        bool secondTry = false;
        // A badly decoded field gets a second try with the other kind of equaliser: after the decision feedback one (which can run away
        // after a wrong decision) the plain one; after the plain one a decision feedback equaliser trained on this field's own decisions.
        // A dynamic channel (a moving echo, A/74 R.1 / R2: up to 5 Hz) has moved on since the previous field the decision feedback taps were
        // trained on: a field with 10 % or more of its segments lost is equalised again with taps solved from its own decoded symbols (3.9: the
        // plain equaliser only, and only from 20 %), then, while still 20 % or more are lost, with the plain one. ATSC_OLDDROP=1: 3.9's order.
        static const bool oldRetry = getenv("ATSC_OLDDROP") != nullptr;
        // the order of the other tries (4.0): the same taps following the channel inside the field (when that was not already the first try),
        // taps solved from the field's own decoded symbols, the plain equaliser. A try that loses fewer segments replaces the field's result.
        // While the tracking equaliser wins, it becomes the first try of the next fields (trackOn); after 200 fields that decode clean it stops.
        bool trackWon = false;
        for (int attempt = 0; attempt < 3 && !shed && st.segments > 0; attempt++) {
            int kind;   // 0 tracking, 1 self-trained decision feedback, 2 plain
            if (oldRetry) { if (attempt > 0) break; kind = usePrev ? 2 : 1; if (!(st.rsFailed * 5 > st.segments)) break; }
            else {
                kind = attempt;
                if (kind == 0 && (trackedNow || noTrack || !trained)) continue;
                if (kind < 2 ? !(st.rsFailed * 10 > st.segments) : !(st.rsFailed * 5 > st.segments)) break;
            }
            Taps alt;
            std::vector<float> lv2, hv2;
            bool haveAlt = false;
            if (kind == 0) { alt = tp; haveAlt = true; }
            else if (kind == 2) haveAlt = trainFF(view, fsLv, alt);
            else {
                std::vector<float> selfLv;
                levelsFromPath(fsLv, psym, hv, tp.B, selfLv);
                haveAlt = trainDFE(view, view, fsLv, selfLv, lv, 1e-4, alt);
            }
            if (haveAlt) {
                const float* h2 = (usePrev && alt.B > 0 && prevLv.size() >= (size_t)kFieldSyms) ? &prevLv[(size_t)(kFieldSyms - alt.B)] : nullptr;
                Taps te;
                const double snr2 = kind == 0 ? equalizeTrack(view, fsLv, alt, h2, lv2, hv2, te) : equalize(view, fsLv, alt, h2, lv2, hv2);
                if (snr2 >= 9.0) {
                    FieldDecoder keep = dec;
                    dec = backup;
                    FieldStats st2;
                    std::vector<uint8_t> out2((size_t)kDataSegs * kTsBytes), psym2((size_t)kFieldSyms, 0);
                    const std::vector<float> lv2d = scaled(lv2);
                    const int np2 = dec.decode(lv2d.data(), out2.data(), &st2, psym2.data());
                    if (st2.rsFailed < st.rsFailed) {
                        secondTry = true;
                        if (kind == 0) trackWon = true;
                        st = st2; np = np2; out = std::move(out2); psym = std::move(psym2); lv = std::move(lv2); hv = std::move(hv2); tp = alt; eqLast = alt;
                        snrAvg = snr2; measureData();
                    } else dec = keep;
                }
            }
        }
        if (!noEcho && st.segments > 0 && st.rsFailed * 10 > st.segments && echoDue(job, fsLv)) {
            const bool won = runEcho(job, fsLv, backup, &st, tD0);
            echoResult(won);
            if (won) return;
        }
        if (trackWon) { trackOn = true; trackClean = 0; }
        else if (trackOn) { if (st.segments > 0 && st.rsFailed == 0) { if (++trackClean >= 200) trackOn = false; } else trackClean = 0; }
        tVit += now() - tM2;
        stRetry.stop();
        DECT2_STAGE("atsc.stats");
        if (dbg) fprintf(stderr, "[atsc] field start %lld parity %d: snr %.1f data %.1f  RS clean %d corr %d fail %d np %d%s%s\n", (long long)(f0 / kSegSyms), job.parity, snr, dataSnrAvg, st.rsClean, st.rsCorrected, st.rsFailed, np, usePrev ? "  (DFE, trained with the previous field)" : "", secondTry ? "  (second try with the other equaliser)" : "");
        // One pass over the data symbols for both figures below: the sums of l*l, l*t and t*t (l the equalised level, t the level of the decoded
        // path); with the gain G applied, the distance is sum (G l - t)^2 = G^2 sum l*l - 2 G sum l*t + sum t*t.
        double sll = 0, slt = 0, stt = 0; int cnt = 0;
        if (st.segments > 0)
            for (int sg = 1; sg < kFieldSegs; sg++) {
                const float* l = &lv[(size_t)sg * kSegSyms];
                const uint8_t* ps = &psym[(size_t)sg * kSegSyms];
                float a[4] = {}, b[4] = {}, c[4] = {};   // a segment in float (four partial sums of 207 terms), the field in double
                static_assert((kSegSyms - 4) % 4 == 0, "whole groups of four");
                for (int i = 4; i < kSegSyms; i += 4)
                    for (int j = 0; j < 4; j++) { const float t = levelOf(ps[i + j]), x = l[i + j]; a[j] += x * x; b[j] += x * t; c[j] += t * t; }
                sll += (a[0] + a[1]) + (a[2] + a[3]); slt += (b[0] + b[1]) + (b[2] + b[3]); stt += (c[0] + c[1]) + (c[2] + c[3]); cnt += kSegSyms - 4;
            }
        // The gain of the equalised levels against the decoded symbols (decision directed): the next field is corrected by it.
        if (st.segments > 0 && st.rsFailed * 2 <= st.segments) {
            const double sxy = slt * gainCorr, sxx = stt;
            if (sxx > 0 && sxy > 0) {
                const double g = sxy / sxx;   // 1 when the levels sit where the decoder expects them
                gainCorr = std::max(0.95, std::min(1.15, gainCorr / std::pow(g, 0.7)));
            }
        }
        // The noise on the equalised symbols, measured against the symbols of the decoded trellis path: unlike the distance to the nearest of the
        // eight levels (which cannot exceed one level step and so reads too good on a noisy signal) this stays honest down to low SNR.
        double pathMse = 1e9;   // mean square distance of the equalised symbols to the decoded path: the noise power while the path is right
        if (st.segments > 0 && cnt > 0) {
            pathMse = std::max(0.0, (gainCorr * gainCorr * sll - 2.0 * gainCorr * slt + stt) / cnt);
            if (st.rsFailed * 4 <= st.segments) {
                const double dsnr = 10.0 * std::log10(21.0 / std::max(pathMse, 1e-6));
                dataSnrAvg = dataSnrAvg == 0 ? dsnr : dataSnrAvg + 0.3 * (dsnr - dataSnrAvg);
            }
        }
        if (levelTap) levelTap(lv);
        // a field whose decisions are good enough (not necessarily perfect: the trellis path is right far more often than Reed-Solomon) trains the next one
        if (st.segments == kDataSegs && pathMse < 1.6) cleanFields++; else cleanFields = 0;
        {   // this field's decisions train the next field
            prevS = *view.s; prevBase = job.base; prevF0 = f0; prevY = lv;
            levelsFromPath(fsLv, psym, hv, tp.B, prevLv);
            havePrev = true;
        }
        if (st.segments) { const double r = (double)st.rsFailed / st.segments; segErr = segErr + 0.3 * (r - segErr); }
        if (np > 0 && cb) {
            const double secs = (double)np * 0.0000774;   // one packet per data segment: 832 symbols / 10.76 MHz
            mh.feed(out.data(), (size_t)np);
            deliver(out.data(), (size_t)np, secs);
            if (jobEpoch == epoch) tsFlow = 6;
        } else if (tsFlow > 0) tsFlow--;
        publishDec(true, &st);
    }

    void publish(bool force) {
        const auto now = std::chrono::steady_clock::now();
        if (!force && now - lastPub < std::chrono::milliseconds(60)) return;
        lastPub = now;
        std::lock_guard<std::mutex> lk(mu);
        AtscTelemetry nt = t;
        nt.valid = true;
        nt.pilot = pilotLock;
        nt.segSync = seg;
        nt.fieldSync = fieldLock;
        nt.tsOk = tsFlow > 0;
        nt.fieldParity = parity;
        nt.cfoHz = (omega - omega0) * fs2 / (2.0 * kPi) + shiftHz;
        nt.sroPpm = rr / 2.0 * 1e6;
        nt.pilotDb = pilotRel > 0 ? 20.0 * std::log10(pilotRel) : -99;
        nt.syncQuality = syncQ;
        nt.eqCursor = kNF;   // index of the main tap; lower indices are later samples
        nt.seq = pub.seq + 1;
        pub = std::move(nt);
        t.seq = pub.seq;
    }
    std::mutex mu;
    AtscTelemetry pub;
};

} // namespace atsc

struct AtscReceiver::Impl {
    atsc::Core c;
};

AtscReceiver::AtscReceiver() : p_(new Impl) {}
AtscReceiver::~AtscReceiver() = default;
void AtscReceiver::configure(double inputRateHz) { p_->c.configure(inputRateHz); }
void AtscReceiver::reset() { if (p_->c.ok) { p_->c.resetAcq(); p_->c.reset(); } }
void AtscReceiver::flush() { p_->c.flush(); }
void AtscReceiver::setBlocking(bool b) { p_->c.blocking = b; }
bool AtscReceiver::rateOk() const { return p_->c.ok; }
void AtscReceiver::setLevelTap(std::function<void(const std::vector<float>&)> f) { p_->c.levelTap = std::move(f); }
void AtscReceiver::setPacketCallback(std::function<void(const uint8_t*, size_t, double)> cb) { p_->c.cb = std::move(cb); }
void AtscReceiver::feed(const cf32* x, size_t n) {
    if (!p_->c.ok || !n) return;
    DECT2_STAGE("atsc.input");
    DenormalsOff ftz;   // x86: flush denormals while the receiver runs on the caller's thread (restored on return)
    std::vector<cf32> v(x, x + n);
    // one bad sample would poison every loop for good: such samples become 0. A vectorised test for any first (an exponent of all ones), the
    // per-sample loop only when there is one.
    uint32_t anyBad = 0;
    for (size_t i = 0; i < 2 * n; i++) { uint32_t u; std::memcpy(&u, reinterpret_cast<const float*>(v.data()) + i, 4); anyBad |= (uint32_t)((u & 0x7f800000u) == 0x7f800000u); }
    if (anyBad) for (auto& s : v) if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) s = cf32(0, 0);
    p_->c.processInput(v, n);
    static long cnt = 0;
    if (getenv("ATSC_PROF") && ++cnt % 195 == 0) fprintf(stderr, "[atsc] time: pfb+pll %.2f s, symbol clock+fields %.2f s, field decode %.2f s (LS fit %.2f, equalise %.2f, trellis+RS %.2f)\n", p_->c.tPfb, p_->c.tCd, p_->c.tDec, p_->c.tLs, p_->c.tEq, p_->c.tVit);
}
bool AtscReceiver::telemetry(AtscTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->c.mu);
    std::lock_guard<std::mutex> lk2(p_->c.dmu);
    const uint64_t seq = p_->c.pub.seq + p_->c.decOut.seq;
    if (seq <= lastSeq) return false;
    out = p_->c.pub;
    const auto& d = p_->c.decOut;
    out.fields = d.fields; out.segments = d.segments; out.rsClean = d.rsClean; out.rsCorrected = d.rsCorrected; out.rsFailed = d.rsFailed;
    out.snrDb = d.snr; out.dataSnrDb = d.dataSnr; out.segErrorRate = d.segErr; out.eqTrained = d.eqTrained;
    out.eqTaps = d.taps; out.levels = d.levels;
    out.mhPresent = d.mh.present; out.mhPid = d.mh.pid; out.mhSlotShare = d.mh.slotShare;
    out.decodeLoad = d.load;
    out.packetsDropped = p_->c.packetsDropped.load();
    out.seq = seq;
    return true;
}
int AtscReceiver::detectLevel() const {
    const auto& c = p_->c;
    if (c.tsFlow > 0) return 4;
    if (c.fieldLock) return 3;
    if (c.seg) return 2;
    if (c.pilotLock) return 1;
    return 0;
}

} // namespace dect2
