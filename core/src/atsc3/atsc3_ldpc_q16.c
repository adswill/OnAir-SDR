// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/atsc3/atsc3_ldpc_q16.h"

#if defined(__x86_64__) && defined(__GNUC__)

#include <immintrin.h>
#include <string.h>

#define Q16_AVX2 __attribute__((target("avx2,fma")))
#define Q16_INLINE static inline __attribute__((always_inline, target("avx2,fma")))

enum {
    LANES = 16,          // code words per vector
    MAX_DEGREE = 128,
    POST_MAX = 24576,    // posteriors
    MSG_MAX = 8191,      // check messages; POST_MAX + MSG_MAX stays inside int16
    CHECK_WORDS = 48     // per check: magnitude for the other edges, magnitude for the smallest edge, position of the smallest (one vector each)
};

// the layout of the caller's scratch memory
typedef struct {
    int16_t* post;    // n * 16 posteriors
    int16_t* check;   // nc * CHECK_WORDS
    int16_t* sign;    // one word per edge, bit b = the message to that edge is negative in code word b
} State;

int32_t dect2_ldpc_q16_available(void) {
    __builtin_cpu_init();
    return __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
}

Q16_INLINE __m256i load16(const int16_t* p) { return _mm256_loadu_si256((const __m256i*)p); }
Q16_INLINE void store16(int16_t* p, __m256i v) { _mm256_storeu_si256((__m256i*)p, v); }

// one bit per lane of a 0 / -1 mask
Q16_INLINE uint16_t laneBits(__m256i mask) {
    return (uint16_t)_mm_movemask_epi8(_mm_packs_epi16(_mm256_castsi256_si128(mask), _mm256_extracti128_si256(mask, 1)));
}

// log(1 + e^-t), t >= 0, as the largest of four tangents of the curve (the form of dect2/dsp/minsum_corr.h)
Q16_INLINE __m256 softplusNeg(__m256 t) {
    const __m256 a = _mm256_max_ps(_mm256_sub_ps(_mm256_set1_ps(0.6854f), _mm256_mul_ps(_mm256_set1_ps(0.4378f), t)),
                                   _mm256_sub_ps(_mm256_set1_ps(0.5822f), _mm256_mul_ps(_mm256_set1_ps(0.2689f), t)));
    const __m256 b = _mm256_max_ps(_mm256_sub_ps(_mm256_set1_ps(0.3653f), _mm256_mul_ps(_mm256_set1_ps(0.1192f), t)),
                                   _mm256_sub_ps(_mm256_set1_ps(0.1323f), _mm256_mul_ps(_mm256_set1_ps(0.0293f), t)));
    return _mm256_max_ps(_mm256_setzero_ps(), _mm256_max_ps(a, b));
}

// eight lanes of the correction: the corrected smallest magnitude in integer units
Q16_INLINE __m256i boxHalf(__m128i min1, __m128i min2, __m256 scale, __m256 invScale) {
    const __m256i i1 = _mm256_cvtepi16_epi32(min1);
    const __m256 a = _mm256_mul_ps(_mm256_cvtepi32_ps(i1), invScale);
    const __m256 b = _mm256_mul_ps(_mm256_cvtepi32_ps(_mm256_cvtepi16_epi32(min2)), invScale);
    const __m256 delta = _mm256_sub_ps(softplusNeg(_mm256_add_ps(a, b)), softplusNeg(_mm256_sub_ps(b, a)));
    const __m256i r = _mm256_add_epi32(i1, _mm256_cvtps_epi32(_mm256_mul_ps(delta, scale)));
    return _mm256_max_epi32(r, _mm256_setzero_si256());
}

Q16_INLINE __m256i boxMin(__m256i min1, __m256i min2, __m256 scale, __m256 invScale) {
    const __m256i lo = boxHalf(_mm256_castsi256_si128(min1), _mm256_castsi256_si128(min2), scale, invScale);
    const __m256i hi = boxHalf(_mm256_extracti128_si256(min1, 1), _mm256_extracti128_si256(min2, 1), scale, invScale);
    // packs works within each 128-bit half: put the four 64-bit parts back in lane order
    return _mm256_permute4x64_epi64(_mm256_packs_epi32(lo, hi), 0xD8);
}

// one layered sweep over all checks
Q16_AVX2 static void sweep(const State* s, int32_t nc, const int32_t* cptr, const int32_t* cidx, int16_t alpha, int32_t corr, float scale) {
    const __m256i zero = _mm256_setzero_si256();
    const __m256i bitOfLane = _mm256_setr_epi16(1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, (short)0x8000);
    const __m256i a = _mm256_set1_epi16(alpha), msgMax = _mm256_set1_epi16(MSG_MAX);
    const __m256i hiLim = _mm256_set1_epi16(POST_MAX), loLim = _mm256_set1_epi16(-POST_MAX);
    const __m256 vs = _mm256_set1_ps(scale), vi = _mm256_set1_ps(1.0f / scale);
    int16_t in[MAX_DEGREE * LANES];   // variable-to-check messages of the check in hand

    for (int32_t c = 0; c < nc; c++) {
        const int32_t first = cptr[c], deg = cptr[c + 1] - first;
        int16_t* rec = s->check + (size_t)c * CHECK_WORDS;
        const __m256i oldOther = load16(rec), oldBest = load16(rec + 16), oldPos = load16(rec + 32);
        __m256i min1 = _mm256_set1_epi16(32767), min2 = min1, pos = zero, parity = zero;

        for (int32_t e = 0; e < deg; e++) {
            const __m256i set = _mm256_and_si256(_mm256_set1_epi16(s->sign[first + e]), bitOfLane);
            const __m256i wasNeg = _mm256_cmpeq_epi16(set, bitOfLane);
            const __m256i wasMag = _mm256_blendv_epi8(oldOther, oldBest, _mm256_cmpeq_epi16(oldPos, _mm256_set1_epi16((short)e)));
            const __m256i was = _mm256_sub_epi16(_mm256_xor_si256(wasMag, wasNeg), wasNeg);
            const __m256i x = _mm256_subs_epi16(load16(s->post + (size_t)cidx[first + e] * LANES), was);
            store16(in + e * LANES, x);

            const __m256i mag = _mm256_min_epu16(_mm256_abs_epi16(x), _mm256_set1_epi16(32767));
            const __m256i smallest = _mm256_cmpgt_epi16(min1, mag);
            parity = _mm256_xor_si256(parity, _mm256_cmpgt_epi16(zero, x));
            min2 = _mm256_blendv_epi8(_mm256_min_epi16(min2, mag), min1, smallest);
            min1 = _mm256_min_epi16(min1, mag);
            pos = _mm256_blendv_epi8(pos, _mm256_set1_epi16((short)e), smallest);
        }

        const __m256i base = corr ? boxMin(min1, min2, vs, vi) : min1;
        const __m256i other = _mm256_min_epi16(_mm256_mulhrs_epi16(base, a), msgMax);
        const __m256i best = _mm256_min_epi16(_mm256_mulhrs_epi16(min2, a), msgMax);
        store16(rec, other);
        store16(rec + 16, best);
        store16(rec + 32, pos);

        for (int32_t e = 0; e < deg; e++) {
            const __m256i x = load16(in + e * LANES);
            const __m256i neg = _mm256_xor_si256(parity, _mm256_cmpgt_epi16(zero, x));
            const __m256i mag = _mm256_blendv_epi8(other, best, _mm256_cmpeq_epi16(pos, _mm256_set1_epi16((short)e)));
            const __m256i msg = _mm256_sub_epi16(_mm256_xor_si256(mag, neg), neg);
            const __m256i sum = _mm256_max_epi16(_mm256_min_epi16(_mm256_adds_epi16(x, msg), hiLim), loLim);
            store16(s->post + (size_t)cidx[first + e] * LANES, sum);
            s->sign[first + e] = (int16_t)laneBits(neg);
        }
    }
}

// the number of failing checks of every word
Q16_AVX2 static void countFailed(const int16_t* post, int32_t nc, const int32_t* cptr, const int32_t* cidx, int32_t failed[LANES]) {
    const __m256i zero = _mm256_setzero_si256();
    memset(failed, 0, LANES * sizeof(int32_t));
    for (int32_t c0 = 0; c0 < nc; c0 += 32000) {   // so that the 16-bit counters cannot overflow
        const int32_t c1 = nc - c0 > 32000 ? c0 + 32000 : nc;
        __m256i count = zero;
        for (int32_t c = c0; c < c1; c++) {
            __m256i parity = zero;
            for (int32_t e = cptr[c]; e < cptr[c + 1]; e++)
                parity = _mm256_xor_si256(parity, _mm256_cmpgt_epi16(zero, load16(post + (size_t)cidx[e] * LANES)));
            count = _mm256_sub_epi16(count, parity);
        }
        int16_t part[LANES];
        store16(part, count);
        for (int b = 0; b < LANES; b++) failed[b] += part[b];
    }
}

// llr * scale, rounded half away from zero and limited to the posterior range
static int16_t quantise(float x) {
    if (x >= (float)POST_MAX) return POST_MAX;
    if (x <= (float)-POST_MAX) return -POST_MAX;
    if (x != x) return 0;
    int32_t i = (int32_t)x;
    const float frac = x - (float)i;
    i += (frac >= 0.5f) - (frac <= -0.5f);
    return (int16_t)i;
}

int32_t dect2_ldpc_layered_q16(const float* llr, int32_t nblk, int32_t n, int32_t nc, int32_t nedges, const int32_t* cptr, const int32_t* cidx,
                               int32_t iters, float alpha, float scale, int32_t corr, int32_t abort_k, int32_t abort_t, int32_t abort_stall,
                               uint8_t* bits, uint8_t* conv, int32_t* its, int32_t* bad, int16_t* work) {
    if (!dect2_ldpc_q16_available()) return -3;
    if (nblk < 1 || nblk > LANES) return -2;
    for (int32_t c = 0; c < nc; c++)
        if (cptr[c + 1] - cptr[c] > MAX_DEGREE) return -1;

    State s;
    s.post = work;
    s.check = s.post + (size_t)n * LANES;
    s.sign = s.check + (size_t)nc * CHECK_WORDS;
    memset(s.check, 0, ((size_t)nc * CHECK_WORDS + (size_t)nedges) * sizeof(int16_t));
    memset(s.post, 0, (size_t)n * LANES * sizeof(int16_t));   // unused lanes stay zero
    for (int32_t b = 0; b < nblk; b++) {
        const float* in = llr + (size_t)b * n;
        for (int32_t v = 0; v < n; v++) s.post[(size_t)v * LANES + b] = quantise(in[v] * scale);
    }

    float af = alpha * 32768.0f + 0.5f;
    const int16_t a = (int16_t)(af >= 32767.0f ? 32767 : af > 0.0f ? (int32_t)af : 0);

    uint32_t open = (1u << nblk) - 1u;   // words not yet written out
    int32_t failed[LANES], last[LANES], stall[LANES] = {0};
    for (int32_t it = 0;; it++) {
        countFailed(s.post, nc, cptr, cidx, failed);
        for (int32_t b = 0; b < nblk; b++) {
            if (!(open & (1u << b))) continue;
            if (it > 0) stall[b] = failed[b] < last[b] ? 0 : stall[b] + 1;
            last[b] = failed[b];
            const int giveUp = abort_k > 0 && it >= abort_k &&
                               ((abort_t > 0 && failed[b] >= abort_t) || (abort_stall > 0 && stall[b] >= abort_stall));
            if (failed[b] != 0 && !giveUp && it < iters) continue;
            // the word is finished: its output is taken now, whatever later sweeps do to the lane
            uint8_t* out = bits + (size_t)b * n;
            for (int32_t v = 0; v < n; v++) out[v] = s.post[(size_t)v * LANES + b] < 0;
            conv[b] = failed[b] == 0;
            its[b] = it;
            bad[b] = failed[b];
            open &= ~(1u << b);
        }
        if (!open) break;
        sweep(&s, nc, cptr, cidx, a, corr, scale);
    }
    return 0;
}

#else   // other processors and compilers: not available

int32_t dect2_ldpc_q16_available(void) { return 0; }

int32_t dect2_ldpc_layered_q16(const float* llr, int32_t nblk, int32_t n, int32_t nc, int32_t nedges, const int32_t* cptr, const int32_t* cidx,
                               int32_t iters, float alpha, float scale, int32_t corr, int32_t abort_k, int32_t abort_t, int32_t abort_stall,
                               uint8_t* bits, uint8_t* conv, int32_t* its, int32_t* bad, int16_t* work) {
    (void)llr; (void)nblk; (void)n; (void)nc; (void)nedges; (void)cptr; (void)cidx; (void)iters; (void)alpha; (void)scale; (void)corr;
    (void)abort_k; (void)abort_t; (void)abort_stall; (void)bits; (void)conv; (void)its; (void)bad; (void)work;
    return -3;
}

#endif
