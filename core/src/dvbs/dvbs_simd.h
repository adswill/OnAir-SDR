// Dot products for the DVB-S/S2 filters: one set of taps against several data windows (n a multiple of 8).
// NEON and SSE2 intrinsics where available, plain code with independent partial sums elsewhere.
#pragma once
#include <cstddef>
#include "dect2/dsp/simd.h"
#if (defined(__ARM_NEON) || defined(__aarch64__)) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#define DVBS_NEON 1
#elif defined(__SSE2__) && !defined(DECT2_NO_SIMD)
#include <emmintrin.h>
#define DVBS_SSE2 1
#endif

#if defined(DECT2_X86_DISPATCH) && defined(DVBS_SSE2)
#include <immintrin.h>
#define DVBS_AVX2_DOT 1
// AVX2 / AVX-512 without fused multiply-add (the timing loop's rounding must stay unfused for VL-SNR acquisition).
// Avoid "no-fma" in target(): Clang drops AVX-512 when "no-fma" is given, and GCC rejects inlining <immintrin.h>
// always_inline intrinsics into a "no-fma" target when FMA is enabled globally (-march=native / -march=x86-64-v3 / -mfma).
// Turning FP contraction off prevents implicit mul+add fusion cleanly on both compilers while keeping explicit _mm*_fmadd_ps intact.
#if defined(__clang__)
#define DVBS_AVX2_NOFMA_ATTR __attribute__((target("avx2")))
#define DVBS_AVX512_NOFMA_ATTR __attribute__((target("avx512f,avx512vl")))
#pragma clang fp contract(off)
#else
#define DVBS_AVX2_NOFMA_ATTR __attribute__((target("avx2"), optimize("fp-contract=off")))
#define DVBS_AVX512_NOFMA_ATTR __attribute__((target("avx512f,avx512vl"), optimize("fp-contract=off")))
#endif
#endif

namespace dect2 {
namespace dvbs {

#if defined(DVBS_AVX2_DOT)
inline bool dvbsCpuHasAvx512f() {
    static const bool v = [] {
        const char* o = getenv("ONAIR_SIMD");
        if (o && (!strcmp(o, "avx2") || !strcmp(o, "sse4") || !strcmp(o, "sse2") || !strcmp(o, "off"))) return false;
        __builtin_cpu_init();
        return __builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512vl");
    }();
    return v;
}

DECT2_AVX2_TARGET DECT2_SIMD_BODY __m128 sumPairsAvx2(__m256 a, __m256 b) {
    const __m128 lo = _mm_add_ps(_mm256_castps256_ps128(a), _mm256_extractf128_ps(a, 1));
    const __m128 hi = _mm_add_ps(_mm256_castps256_ps128(b), _mm256_extractf128_ps(b, 1));
    // Sum 4 lanes of lo into lane 0 and 4 lanes of hi into lane 1 without vhaddps.
    const __m128 t0 = _mm_unpacklo_ps(lo, hi);     // [lo0, hi0, lo1, hi1]
    const __m128 t1 = _mm_unpackhi_ps(lo, hi);     // [lo2, hi2, lo3, hi3]
    const __m128 s = _mm_add_ps(t0, t1);           // [lo0+2, hi0+2, lo1+3, hi1+3]
    return _mm_add_ps(s, _mm_movehl_ps(s, s));     // [sum(lo), sum(hi), ...]
}

DECT2_AVX2_TARGET DECT2_SIMD_BODY void dot2Avx2(const float* h, const float* a0, const float* a1, int n, float* out) {
    const __m256 h0 = _mm256_loadu_ps(h), h1 = _mm256_loadu_ps(h + 8);
    __m256 s0 = _mm256_fmadd_ps(h1, _mm256_loadu_ps(a0 + 8), _mm256_mul_ps(h0, _mm256_loadu_ps(a0)));
    __m256 s1 = _mm256_fmadd_ps(h1, _mm256_loadu_ps(a1 + 8), _mm256_mul_ps(h0, _mm256_loadu_ps(a1)));
    if (n != 16) {
        for (int i = 16; i < n; i += 8) {
            const __m256 hv = _mm256_loadu_ps(h + i);
            s0 = _mm256_fmadd_ps(hv, _mm256_loadu_ps(a0 + i), s0);
            s1 = _mm256_fmadd_ps(hv, _mm256_loadu_ps(a1 + i), s1);
        }
    }
    _mm_storel_pi(reinterpret_cast<__m64*>(out), sumPairsAvx2(s0, s1));
}

DVBS_AVX2_NOFMA_ATTR DECT2_SIMD_BODY void dot4Avx2(const float* h, const float* a0, const float* a1, const float* a2, const float* a3, int n, float* out) {
    __m256 s0, s1, s2, s3;
    if (n == 24) {
        const __m256 h0 = _mm256_loadu_ps(h), h1 = _mm256_loadu_ps(h + 8), h2 = _mm256_loadu_ps(h + 16);
        s0 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a0)), _mm256_mul_ps(h1, _mm256_loadu_ps(a0 + 8))), _mm256_mul_ps(h2, _mm256_loadu_ps(a0 + 16)));
        s1 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a1)), _mm256_mul_ps(h1, _mm256_loadu_ps(a1 + 8))), _mm256_mul_ps(h2, _mm256_loadu_ps(a1 + 16)));
        s2 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a2)), _mm256_mul_ps(h1, _mm256_loadu_ps(a2 + 8))), _mm256_mul_ps(h2, _mm256_loadu_ps(a2 + 16)));
        s3 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a3)), _mm256_mul_ps(h1, _mm256_loadu_ps(a3 + 8))), _mm256_mul_ps(h2, _mm256_loadu_ps(a3 + 16)));
    } else if (n == 32) {
        const __m256 h0 = _mm256_loadu_ps(h), h1 = _mm256_loadu_ps(h + 8), h2 = _mm256_loadu_ps(h + 16), h3 = _mm256_loadu_ps(h + 24);
        s0 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a0)), _mm256_mul_ps(h1, _mm256_loadu_ps(a0 + 8))),
                           _mm256_add_ps(_mm256_mul_ps(h2, _mm256_loadu_ps(a0 + 16)), _mm256_mul_ps(h3, _mm256_loadu_ps(a0 + 24))));
        s1 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a1)), _mm256_mul_ps(h1, _mm256_loadu_ps(a1 + 8))),
                           _mm256_add_ps(_mm256_mul_ps(h2, _mm256_loadu_ps(a1 + 16)), _mm256_mul_ps(h3, _mm256_loadu_ps(a1 + 24))));
        s2 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a2)), _mm256_mul_ps(h1, _mm256_loadu_ps(a2 + 8))),
                           _mm256_add_ps(_mm256_mul_ps(h2, _mm256_loadu_ps(a2 + 16)), _mm256_mul_ps(h3, _mm256_loadu_ps(a2 + 24))));
        s3 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a3)), _mm256_mul_ps(h1, _mm256_loadu_ps(a3 + 8))),
                           _mm256_add_ps(_mm256_mul_ps(h2, _mm256_loadu_ps(a3 + 16)), _mm256_mul_ps(h3, _mm256_loadu_ps(a3 + 24))));
    } else {
        s0 = _mm256_setzero_ps(); s1 = s0; s2 = s0; s3 = s0;
        for (int i = 0; i < n; i += 8) {
            const __m256 hv = _mm256_loadu_ps(h + i);
            s0 = _mm256_add_ps(s0, _mm256_mul_ps(hv, _mm256_loadu_ps(a0 + i)));
            s1 = _mm256_add_ps(s1, _mm256_mul_ps(hv, _mm256_loadu_ps(a1 + i)));
            s2 = _mm256_add_ps(s2, _mm256_mul_ps(hv, _mm256_loadu_ps(a2 + i)));
            s3 = _mm256_add_ps(s3, _mm256_mul_ps(hv, _mm256_loadu_ps(a3 + i)));
        }
    }
    // 4x8 -> 4x4 transpose-add reduction without vhaddps
    const __m128 a = _mm_add_ps(_mm256_castps256_ps128(s0), _mm256_extractf128_ps(s0, 1));
    const __m128 b = _mm_add_ps(_mm256_castps256_ps128(s1), _mm256_extractf128_ps(s1, 1));
    const __m128 c = _mm_add_ps(_mm256_castps256_ps128(s2), _mm256_extractf128_ps(s2, 1));
    const __m128 d = _mm_add_ps(_mm256_castps256_ps128(s3), _mm256_extractf128_ps(s3, 1));
    const __m128 t0 = _mm_unpacklo_ps(a, b), t1 = _mm_unpackhi_ps(a, b);
    const __m128 t2 = _mm_unpacklo_ps(c, d), t3 = _mm_unpackhi_ps(c, d);
    const __m128 p0 = _mm_add_ps(t0, t1), p1 = _mm_add_ps(t2, t3);
    const __m128 r = _mm_add_ps(_mm_movelh_ps(p0, p1), _mm_movehl_ps(p1, p0));
    _mm_storeu_ps(out, r);
}

__attribute__((target("avx512f,avx512vl,fma"))) DECT2_SIMD_BODY void dot2Avx512(const float* h, const float* a0, const float* a1, int n, float* out) {
    __m512 s0, s1;
    if (n == 16) {
        const __m512 hv = _mm512_loadu_ps(h);
        s0 = _mm512_mul_ps(hv, _mm512_loadu_ps(a0));
        s1 = _mm512_mul_ps(hv, _mm512_loadu_ps(a1));
    } else {
        s0 = _mm512_setzero_ps(); s1 = s0;
        int i = 0;
        for (; i + 16 <= n; i += 16) {
            const __m512 hv = _mm512_loadu_ps(h + i);
            s0 = _mm512_fmadd_ps(hv, _mm512_loadu_ps(a0 + i), s0);
            s1 = _mm512_fmadd_ps(hv, _mm512_loadu_ps(a1 + i), s1);
        }
        if (i < n) {
            const __mmask16 km = (__mmask16)((1u << (n - i)) - 1u);
            const __m512 hv = _mm512_maskz_loadu_ps(km, h + i);
            s0 = _mm512_fmadd_ps(hv, _mm512_maskz_loadu_ps(km, a0 + i), s0);
            s1 = _mm512_fmadd_ps(hv, _mm512_maskz_loadu_ps(km, a1 + i), s1);
        }
    }
    const __m256 y0 = _mm256_add_ps(_mm512_castps512_ps256(s0), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s0), 1)));
    const __m256 y1 = _mm256_add_ps(_mm512_castps512_ps256(s1), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s1), 1)));
    const __m128 lo = _mm_add_ps(_mm256_castps256_ps128(y0), _mm256_extractf128_ps(y0, 1));
    const __m128 hi = _mm_add_ps(_mm256_castps256_ps128(y1), _mm256_extractf128_ps(y1, 1));
    const __m128 t0 = _mm_unpacklo_ps(lo, hi), t1 = _mm_unpackhi_ps(lo, hi);
    const __m128 s = _mm_add_ps(t0, t1);
    _mm_storel_pi(reinterpret_cast<__m64*>(out), _mm_add_ps(s, _mm_movehl_ps(s, s)));
}

DVBS_AVX512_NOFMA_ATTR DECT2_SIMD_BODY void dot4Avx512(const float* h, const float* a0, const float* a1, const float* a2, const float* a3, int n, float* out) {
    __m512 s0, s1, s2, s3;
    if (n == 40) {
        const __m512 h0 = _mm512_loadu_ps(h), h1 = _mm512_loadu_ps(h + 16);
        const __m512 h2 = _mm512_maskz_loadu_ps(0x00FFu, h + 32);
        s0 = _mm512_add_ps(_mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a0)), _mm512_mul_ps(h1, _mm512_loadu_ps(a0 + 16))), _mm512_mul_ps(h2, _mm512_maskz_loadu_ps(0x00FFu, a0 + 32)));
        s1 = _mm512_add_ps(_mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a1)), _mm512_mul_ps(h1, _mm512_loadu_ps(a1 + 16))), _mm512_mul_ps(h2, _mm512_maskz_loadu_ps(0x00FFu, a1 + 32)));
        s2 = _mm512_add_ps(_mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a2)), _mm512_mul_ps(h1, _mm512_loadu_ps(a2 + 16))), _mm512_mul_ps(h2, _mm512_maskz_loadu_ps(0x00FFu, a2 + 32)));
        s3 = _mm512_add_ps(_mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a3)), _mm512_mul_ps(h1, _mm512_loadu_ps(a3 + 16))), _mm512_mul_ps(h2, _mm512_maskz_loadu_ps(0x00FFu, a3 + 32)));
    } else if (n == 32) {
        const __m512 h0 = _mm512_loadu_ps(h), h1 = _mm512_loadu_ps(h + 16);
        s0 = _mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a0)), _mm512_mul_ps(h1, _mm512_loadu_ps(a0 + 16)));
        s1 = _mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a1)), _mm512_mul_ps(h1, _mm512_loadu_ps(a1 + 16)));
        s2 = _mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a2)), _mm512_mul_ps(h1, _mm512_loadu_ps(a2 + 16)));
        s3 = _mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a3)), _mm512_mul_ps(h1, _mm512_loadu_ps(a3 + 16)));
    } else {
        s0 = _mm512_setzero_ps(); s1 = s0; s2 = s0; s3 = s0;
        int i = 0;
        for (; i + 16 <= n; i += 16) {
            const __m512 hv = _mm512_loadu_ps(h + i);
            s0 = _mm512_add_ps(s0, _mm512_mul_ps(hv, _mm512_loadu_ps(a0 + i)));
            s1 = _mm512_add_ps(s1, _mm512_mul_ps(hv, _mm512_loadu_ps(a1 + i)));
            s2 = _mm512_add_ps(s2, _mm512_mul_ps(hv, _mm512_loadu_ps(a2 + i)));
            s3 = _mm512_add_ps(s3, _mm512_mul_ps(hv, _mm512_loadu_ps(a3 + i)));
        }
        if (i < n) {
            const __mmask16 km = (__mmask16)((1u << (n - i)) - 1u);
            const __m512 hv = _mm512_maskz_loadu_ps(km, h + i);
            s0 = _mm512_add_ps(s0, _mm512_mul_ps(hv, _mm512_maskz_loadu_ps(km, a0 + i)));
            s1 = _mm512_add_ps(s1, _mm512_mul_ps(hv, _mm512_maskz_loadu_ps(km, a1 + i)));
            s2 = _mm512_add_ps(s2, _mm512_mul_ps(hv, _mm512_maskz_loadu_ps(km, a2 + i)));
            s3 = _mm512_add_ps(s3, _mm512_mul_ps(hv, _mm512_maskz_loadu_ps(km, a3 + i)));
        }
    }
    const __m256 y0 = _mm256_add_ps(_mm512_castps512_ps256(s0), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s0), 1)));
    const __m256 y1 = _mm256_add_ps(_mm512_castps512_ps256(s1), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s1), 1)));
    const __m256 y2 = _mm256_add_ps(_mm512_castps512_ps256(s2), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s2), 1)));
    const __m256 y3 = _mm256_add_ps(_mm512_castps512_ps256(s3), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s3), 1)));
    const __m128 a = _mm_add_ps(_mm256_castps256_ps128(y0), _mm256_extractf128_ps(y0, 1));
    const __m128 b = _mm_add_ps(_mm256_castps256_ps128(y1), _mm256_extractf128_ps(y1, 1));
    const __m128 c = _mm_add_ps(_mm256_castps256_ps128(y2), _mm256_extractf128_ps(y2, 1));
    const __m128 d = _mm_add_ps(_mm256_castps256_ps128(y3), _mm256_extractf128_ps(y3, 1));
    const __m128 t0 = _mm_unpacklo_ps(a, b), t1 = _mm_unpackhi_ps(a, b);
    const __m128 t2 = _mm_unpacklo_ps(c, d), t3 = _mm_unpackhi_ps(c, d);
    const __m128 p0 = _mm_add_ps(t0, t1), p1 = _mm_add_ps(t2, t3);
    _mm_storeu_ps(out, _mm_add_ps(_mm_movelh_ps(p0, p1), _mm_movehl_ps(p1, p0)));
}

__attribute__((target("avx512f,avx512vl,fma"))) DECT2_SIMD_BODY void dot4FmaAvx512(const float* h, const float* a0, const float* a1, const float* a2, const float* a3, int n, float* out) {
    __m512 s0, s1, s2, s3;
    if (n == 24) {
        const __m512 h0 = _mm512_loadu_ps(h);
        const __m512 h1 = _mm512_maskz_loadu_ps(0x00FFu, h + 16);
        const __m512 hm = _mm512_loadu_ps(h + 4);
        s0 = _mm512_fmadd_ps(h1, _mm512_maskz_loadu_ps(0x00FFu, a0 + 16), _mm512_mul_ps(h0, _mm512_loadu_ps(a0)));
        s1 = _mm512_fmadd_ps(h1, _mm512_maskz_loadu_ps(0x00FFu, a1 + 16), _mm512_mul_ps(h0, _mm512_loadu_ps(a1)));
        s2 = _mm512_mul_ps(hm, _mm512_loadu_ps(a2 + 4));
        s3 = _mm512_mul_ps(hm, _mm512_loadu_ps(a3 + 4));
    } else if (n == 32) {
        const __m512 h0 = _mm512_loadu_ps(h), h1 = _mm512_loadu_ps(h + 16);
        const __m512 hm = _mm512_loadu_ps(h + 8);
        s0 = _mm512_fmadd_ps(h1, _mm512_loadu_ps(a0 + 16), _mm512_mul_ps(h0, _mm512_loadu_ps(a0)));
        s1 = _mm512_fmadd_ps(h1, _mm512_loadu_ps(a1 + 16), _mm512_mul_ps(h0, _mm512_loadu_ps(a1)));
        // Midpoint (a2, a3) is only used by the Gardner TED, not output symbols: center 16 taps hold >99.5% of RRC energy.
        s2 = _mm512_mul_ps(hm, _mm512_loadu_ps(a2 + 8));
        s3 = _mm512_mul_ps(hm, _mm512_loadu_ps(a3 + 8));
    } else if (n == 40) {
        const __m512 h0 = _mm512_loadu_ps(h), h1 = _mm512_loadu_ps(h + 16);
        const __m512 h2 = _mm512_maskz_loadu_ps(0x00FFu, h + 32);
        const __m512 hm = _mm512_loadu_ps(h + 12);
        s0 = _mm512_fmadd_ps(h2, _mm512_maskz_loadu_ps(0x00FFu, a0 + 32), _mm512_fmadd_ps(h1, _mm512_loadu_ps(a0 + 16), _mm512_mul_ps(h0, _mm512_loadu_ps(a0))));
        s1 = _mm512_fmadd_ps(h2, _mm512_maskz_loadu_ps(0x00FFu, a1 + 32), _mm512_fmadd_ps(h1, _mm512_loadu_ps(a1 + 16), _mm512_mul_ps(h0, _mm512_loadu_ps(a1))));
        s2 = _mm512_mul_ps(hm, _mm512_loadu_ps(a2 + 12));
        s3 = _mm512_mul_ps(hm, _mm512_loadu_ps(a3 + 12));
    } else if (n == 48) {
        const __m512 h0 = _mm512_loadu_ps(h), h1 = _mm512_loadu_ps(h + 16), h2 = _mm512_loadu_ps(h + 32);
        const __m512 hm = _mm512_loadu_ps(h + 16);
        s0 = _mm512_fmadd_ps(h2, _mm512_loadu_ps(a0 + 32), _mm512_fmadd_ps(h1, _mm512_loadu_ps(a0 + 16), _mm512_mul_ps(h0, _mm512_loadu_ps(a0))));
        s1 = _mm512_fmadd_ps(h2, _mm512_loadu_ps(a1 + 32), _mm512_fmadd_ps(h1, _mm512_loadu_ps(a1 + 16), _mm512_mul_ps(h0, _mm512_loadu_ps(a1))));
        s2 = _mm512_mul_ps(hm, _mm512_loadu_ps(a2 + 16));
        s3 = _mm512_mul_ps(hm, _mm512_loadu_ps(a3 + 16));
    } else {
        s0 = _mm512_setzero_ps(); s1 = s0; s2 = s0; s3 = s0;
        int i = 0;
        for (; i + 16 <= n; i += 16) {
            const __m512 hv = _mm512_loadu_ps(h + i);
            s0 = _mm512_fmadd_ps(hv, _mm512_loadu_ps(a0 + i), s0);
            s1 = _mm512_fmadd_ps(hv, _mm512_loadu_ps(a1 + i), s1);
            s2 = _mm512_fmadd_ps(hv, _mm512_loadu_ps(a2 + i), s2);
            s3 = _mm512_fmadd_ps(hv, _mm512_loadu_ps(a3 + i), s3);
        }
        if (i < n) {
            const __mmask16 km = (__mmask16)((1u << (n - i)) - 1u);
            const __m512 hv = _mm512_maskz_loadu_ps(km, h + i);
            s0 = _mm512_fmadd_ps(hv, _mm512_maskz_loadu_ps(km, a0 + i), s0);
            s1 = _mm512_fmadd_ps(hv, _mm512_maskz_loadu_ps(km, a1 + i), s1);
            s2 = _mm512_fmadd_ps(hv, _mm512_maskz_loadu_ps(km, a2 + i), s2);
            s3 = _mm512_fmadd_ps(hv, _mm512_maskz_loadu_ps(km, a3 + i), s3);
        }
    }
    const __m256 y0 = _mm256_add_ps(_mm512_castps512_ps256(s0), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s0), 1)));
    const __m256 y1 = _mm256_add_ps(_mm512_castps512_ps256(s1), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s1), 1)));
    const __m256 y2 = _mm256_add_ps(_mm512_castps512_ps256(s2), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s2), 1)));
    const __m256 y3 = _mm256_add_ps(_mm512_castps512_ps256(s3), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s3), 1)));
    const __m128 a = _mm_add_ps(_mm256_castps256_ps128(y0), _mm256_extractf128_ps(y0, 1));
    const __m128 b = _mm_add_ps(_mm256_castps256_ps128(y1), _mm256_extractf128_ps(y1, 1));
    const __m128 c = _mm_add_ps(_mm256_castps256_ps128(y2), _mm256_extractf128_ps(y2, 1));
    const __m128 d = _mm_add_ps(_mm256_castps256_ps128(y3), _mm256_extractf128_ps(y3, 1));
    const __m128 t0 = _mm_unpacklo_ps(a, b), t1 = _mm_unpackhi_ps(a, b);
    const __m128 t2 = _mm_unpacklo_ps(c, d), t3 = _mm_unpackhi_ps(c, d);
    const __m128 p0 = _mm_add_ps(t0, t1), p1 = _mm_add_ps(t2, t3);
    _mm_storeu_ps(out, _mm_add_ps(_mm_movelh_ps(p0, p1), _mm_movehl_ps(p1, p0)));
}

DVBS_AVX2_NOFMA_ATTR DECT2_SIMD_BODY void dot2NoFmaAvx2(const float* h, const float* a0, const float* a1, int n, float* out) {
    __m256 s0, s1;
    if (n == 32) {
        const __m256 h0 = _mm256_loadu_ps(h), h1 = _mm256_loadu_ps(h + 8), h2 = _mm256_loadu_ps(h + 16), h3 = _mm256_loadu_ps(h + 24);
        s0 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a0)), _mm256_mul_ps(h1, _mm256_loadu_ps(a0 + 8))),
                           _mm256_add_ps(_mm256_mul_ps(h2, _mm256_loadu_ps(a0 + 16)), _mm256_mul_ps(h3, _mm256_loadu_ps(a0 + 24))));
        s1 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a1)), _mm256_mul_ps(h1, _mm256_loadu_ps(a1 + 8))),
                           _mm256_add_ps(_mm256_mul_ps(h2, _mm256_loadu_ps(a1 + 16)), _mm256_mul_ps(h3, _mm256_loadu_ps(a1 + 24))));
    } else if (n == 24) {
        const __m256 h0 = _mm256_loadu_ps(h), h1 = _mm256_loadu_ps(h + 8), h2 = _mm256_loadu_ps(h + 16);
        s0 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a0)), _mm256_mul_ps(h1, _mm256_loadu_ps(a0 + 8))), _mm256_mul_ps(h2, _mm256_loadu_ps(a0 + 16)));
        s1 = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(h0, _mm256_loadu_ps(a1)), _mm256_mul_ps(h1, _mm256_loadu_ps(a1 + 8))), _mm256_mul_ps(h2, _mm256_loadu_ps(a1 + 16)));
    } else {
        s0 = _mm256_setzero_ps(); s1 = s0;
        for (int i = 0; i < n; i += 8) {
            const __m256 hv = _mm256_loadu_ps(h + i);
            s0 = _mm256_add_ps(s0, _mm256_mul_ps(hv, _mm256_loadu_ps(a0 + i)));
            s1 = _mm256_add_ps(s1, _mm256_mul_ps(hv, _mm256_loadu_ps(a1 + i)));
        }
    }
    const __m128 lo = _mm_add_ps(_mm256_castps256_ps128(s0), _mm256_extractf128_ps(s0, 1));
    const __m128 hi = _mm_add_ps(_mm256_castps256_ps128(s1), _mm256_extractf128_ps(s1, 1));
    const __m128 t0 = _mm_unpacklo_ps(lo, hi), t1 = _mm_unpackhi_ps(lo, hi);
    const __m128 s = _mm_add_ps(t0, t1);
    _mm_storel_pi(reinterpret_cast<__m64*>(out), _mm_add_ps(s, _mm_movehl_ps(s, s)));
}

DVBS_AVX512_NOFMA_ATTR DECT2_SIMD_BODY void dot2NoFmaAvx512(const float* h, const float* a0, const float* a1, int n, float* out) {
    __m512 s0, s1;
    if (n == 32) {
        const __m512 h0 = _mm512_loadu_ps(h), h1 = _mm512_loadu_ps(h + 16);
        s0 = _mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a0)), _mm512_mul_ps(h1, _mm512_loadu_ps(a0 + 16)));
        s1 = _mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a1)), _mm512_mul_ps(h1, _mm512_loadu_ps(a1 + 16)));
    } else if (n == 40) {
        const __m512 h0 = _mm512_loadu_ps(h), h1 = _mm512_loadu_ps(h + 16), h2 = _mm512_maskz_loadu_ps(0x00FFu, h + 32);
        s0 = _mm512_add_ps(_mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a0)), _mm512_mul_ps(h1, _mm512_loadu_ps(a0 + 16))), _mm512_mul_ps(h2, _mm512_maskz_loadu_ps(0x00FFu, a0 + 32)));
        s1 = _mm512_add_ps(_mm512_add_ps(_mm512_mul_ps(h0, _mm512_loadu_ps(a1)), _mm512_mul_ps(h1, _mm512_loadu_ps(a1 + 16))), _mm512_mul_ps(h2, _mm512_maskz_loadu_ps(0x00FFu, a1 + 32)));
    } else {
        s0 = _mm512_setzero_ps(); s1 = s0;
        int i = 0;
        for (; i + 16 <= n; i += 16) {
            const __m512 hv = _mm512_loadu_ps(h + i);
            s0 = _mm512_add_ps(s0, _mm512_mul_ps(hv, _mm512_loadu_ps(a0 + i)));
            s1 = _mm512_add_ps(s1, _mm512_mul_ps(hv, _mm512_loadu_ps(a1 + i)));
        }
        if (i < n) {
            const __mmask16 km = (__mmask16)((1u << (n - i)) - 1u);
            const __m512 hv = _mm512_maskz_loadu_ps(km, h + i);
            s0 = _mm512_add_ps(s0, _mm512_mul_ps(hv, _mm512_maskz_loadu_ps(km, a0 + i)));
            s1 = _mm512_add_ps(s1, _mm512_mul_ps(hv, _mm512_maskz_loadu_ps(km, a1 + i)));
        }
    }
    const __m256 y0 = _mm256_add_ps(_mm512_castps512_ps256(s0), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s0), 1)));
    const __m256 y1 = _mm256_add_ps(_mm512_castps512_ps256(s1), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s1), 1)));
    const __m128 lo = _mm_add_ps(_mm256_castps256_ps128(y0), _mm256_extractf128_ps(y0, 1));
    const __m128 hi = _mm_add_ps(_mm256_castps256_ps128(y1), _mm256_extractf128_ps(y1, 1));
    const __m128 t0 = _mm_unpacklo_ps(lo, hi), t1 = _mm_unpackhi_ps(lo, hi);
    const __m128 s = _mm_add_ps(t0, t1);
    _mm_storel_pi(reinterpret_cast<__m64*>(out), _mm_add_ps(s, _mm_movehl_ps(s, s)));
}

// Compute 2 full-tap complex dot products (4 floats: a0r, a0i, a1r, a1i) with one 4-way horizontal reduction.
__attribute__((target("avx512f,avx512vl,fma"))) DECT2_SIMD_BODY void dot2x2FmaAvx512(
    const float* hA, const float* arA, const float* aiA,
    const float* hB, const float* arB, const float* aiB, int n, float* out) {
    __m512 s0, s1, s2, s3;
    if (n == 24) {
        const __m512 hA0 = _mm512_loadu_ps(hA), hA1 = _mm512_maskz_loadu_ps(0x00FFu, hA + 16);
        const __m512 hB0 = _mm512_loadu_ps(hB), hB1 = _mm512_maskz_loadu_ps(0x00FFu, hB + 16);
        s0 = _mm512_fmadd_ps(hA1, _mm512_maskz_loadu_ps(0x00FFu, arA + 16), _mm512_mul_ps(hA0, _mm512_loadu_ps(arA)));
        s1 = _mm512_fmadd_ps(hA1, _mm512_maskz_loadu_ps(0x00FFu, aiA + 16), _mm512_mul_ps(hA0, _mm512_loadu_ps(aiA)));
        s2 = _mm512_fmadd_ps(hB1, _mm512_maskz_loadu_ps(0x00FFu, arB + 16), _mm512_mul_ps(hB0, _mm512_loadu_ps(arB)));
        s3 = _mm512_fmadd_ps(hB1, _mm512_maskz_loadu_ps(0x00FFu, aiB + 16), _mm512_mul_ps(hB0, _mm512_loadu_ps(aiB)));
    } else if (n == 32) {
        const __m512 hA0 = _mm512_loadu_ps(hA), hA1 = _mm512_loadu_ps(hA + 16);
        const __m512 hB0 = _mm512_loadu_ps(hB), hB1 = _mm512_loadu_ps(hB + 16);
        s0 = _mm512_fmadd_ps(hA1, _mm512_loadu_ps(arA + 16), _mm512_mul_ps(hA0, _mm512_loadu_ps(arA)));
        s1 = _mm512_fmadd_ps(hA1, _mm512_loadu_ps(aiA + 16), _mm512_mul_ps(hA0, _mm512_loadu_ps(aiA)));
        s2 = _mm512_fmadd_ps(hB1, _mm512_loadu_ps(arB + 16), _mm512_mul_ps(hB0, _mm512_loadu_ps(arB)));
        s3 = _mm512_fmadd_ps(hB1, _mm512_loadu_ps(aiB + 16), _mm512_mul_ps(hB0, _mm512_loadu_ps(aiB)));
    } else if (n == 40) {
        const __m512 hA0 = _mm512_loadu_ps(hA), hA1 = _mm512_loadu_ps(hA + 16), hA2 = _mm512_maskz_loadu_ps(0x00FFu, hA + 32);
        const __m512 hB0 = _mm512_loadu_ps(hB), hB1 = _mm512_loadu_ps(hB + 16), hB2 = _mm512_maskz_loadu_ps(0x00FFu, hB + 32);
        s0 = _mm512_fmadd_ps(hA2, _mm512_maskz_loadu_ps(0x00FFu, arA + 32), _mm512_fmadd_ps(hA1, _mm512_loadu_ps(arA + 16), _mm512_mul_ps(hA0, _mm512_loadu_ps(arA))));
        s1 = _mm512_fmadd_ps(hA2, _mm512_maskz_loadu_ps(0x00FFu, aiA + 32), _mm512_fmadd_ps(hA1, _mm512_loadu_ps(aiA + 16), _mm512_mul_ps(hA0, _mm512_loadu_ps(aiA))));
        s2 = _mm512_fmadd_ps(hB2, _mm512_maskz_loadu_ps(0x00FFu, arB + 32), _mm512_fmadd_ps(hB1, _mm512_loadu_ps(arB + 16), _mm512_mul_ps(hB0, _mm512_loadu_ps(arB))));
        s3 = _mm512_fmadd_ps(hB2, _mm512_maskz_loadu_ps(0x00FFu, aiB + 32), _mm512_fmadd_ps(hB1, _mm512_loadu_ps(aiB + 16), _mm512_mul_ps(hB0, _mm512_loadu_ps(aiB))));
    } else if (n == 48) {
        const __m512 hA0 = _mm512_loadu_ps(hA), hA1 = _mm512_loadu_ps(hA + 16), hA2 = _mm512_loadu_ps(hA + 32);
        const __m512 hB0 = _mm512_loadu_ps(hB), hB1 = _mm512_loadu_ps(hB + 16), hB2 = _mm512_loadu_ps(hB + 32);
        s0 = _mm512_fmadd_ps(hA2, _mm512_loadu_ps(arA + 32), _mm512_fmadd_ps(hA1, _mm512_loadu_ps(arA + 16), _mm512_mul_ps(hA0, _mm512_loadu_ps(arA))));
        s1 = _mm512_fmadd_ps(hA2, _mm512_loadu_ps(aiA + 32), _mm512_fmadd_ps(hA1, _mm512_loadu_ps(aiA + 16), _mm512_mul_ps(hA0, _mm512_loadu_ps(aiA))));
        s2 = _mm512_fmadd_ps(hB2, _mm512_loadu_ps(arB + 32), _mm512_fmadd_ps(hB1, _mm512_loadu_ps(arB + 16), _mm512_mul_ps(hB0, _mm512_loadu_ps(arB))));
        s3 = _mm512_fmadd_ps(hB2, _mm512_loadu_ps(aiB + 32), _mm512_fmadd_ps(hB1, _mm512_loadu_ps(aiB + 16), _mm512_mul_ps(hB0, _mm512_loadu_ps(aiB))));
    } else {
        s0 = _mm512_setzero_ps(); s1 = s0; s2 = s0; s3 = s0;
        int i = 0;
        for (; i + 16 <= n; i += 16) {
            const __m512 hAv = _mm512_loadu_ps(hA + i), hBv = _mm512_loadu_ps(hB + i);
            s0 = _mm512_fmadd_ps(hAv, _mm512_loadu_ps(arA + i), s0);
            s1 = _mm512_fmadd_ps(hAv, _mm512_loadu_ps(aiA + i), s1);
            s2 = _mm512_fmadd_ps(hBv, _mm512_loadu_ps(arB + i), s2);
            s3 = _mm512_fmadd_ps(hBv, _mm512_loadu_ps(aiB + i), s3);
        }
        if (i < n) {
            const __mmask16 km = (__mmask16)((1u << (n - i)) - 1u);
            const __m512 hAv = _mm512_maskz_loadu_ps(km, hA + i), hBv = _mm512_maskz_loadu_ps(km, hB + i);
            s0 = _mm512_fmadd_ps(hAv, _mm512_maskz_loadu_ps(km, arA + i), s0);
            s1 = _mm512_fmadd_ps(hAv, _mm512_maskz_loadu_ps(km, aiA + i), s1);
            s2 = _mm512_fmadd_ps(hBv, _mm512_maskz_loadu_ps(km, arB + i), s2);
            s3 = _mm512_fmadd_ps(hBv, _mm512_maskz_loadu_ps(km, aiB + i), s3);
        }
    }
    const __m256 y0 = _mm256_add_ps(_mm512_castps512_ps256(s0), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s0), 1)));
    const __m256 y1 = _mm256_add_ps(_mm512_castps512_ps256(s1), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s1), 1)));
    const __m256 y2 = _mm256_add_ps(_mm512_castps512_ps256(s2), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s2), 1)));
    const __m256 y3 = _mm256_add_ps(_mm512_castps512_ps256(s3), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s3), 1)));
    const __m128 a = _mm_add_ps(_mm256_castps256_ps128(y0), _mm256_extractf128_ps(y0, 1));
    const __m128 b = _mm_add_ps(_mm256_castps256_ps128(y1), _mm256_extractf128_ps(y1, 1));
    const __m128 c = _mm_add_ps(_mm256_castps256_ps128(y2), _mm256_extractf128_ps(y2, 1));
    const __m128 d = _mm_add_ps(_mm256_castps256_ps128(y3), _mm256_extractf128_ps(y3, 1));
    const __m128 t0 = _mm_unpacklo_ps(a, b), t1 = _mm_unpackhi_ps(a, b);
    const __m128 t2 = _mm_unpacklo_ps(c, d), t3 = _mm_unpackhi_ps(c, d);
    const __m128 p0 = _mm_add_ps(t0, t1), p1 = _mm_add_ps(t2, t3);
    _mm_storeu_ps(out, _mm_add_ps(_mm_movelh_ps(p0, p1), _mm_movehl_ps(p1, p0)));
}

// Compute center-16-tap Gardner TED midpoint (mr, mi) in 2 ZMM multiplies.
__attribute__((target("avx512f,avx512vl,fma"))) DECT2_SIMD_BODY void dot2Mid16FmaAvx512(const float* h, const float* a0, const float* a1, int n, float* out) {
    __m512 s0, s1;
    if (n >= 16) {
        const int off = (n - 16) >> 1;
        const __m512 hm = _mm512_loadu_ps(h + off);
        s0 = _mm512_mul_ps(hm, _mm512_loadu_ps(a0 + off));
        s1 = _mm512_mul_ps(hm, _mm512_loadu_ps(a1 + off));
    } else {
        const __mmask16 km = (__mmask16)((1u << n) - 1u);
        const __m512 hm = _mm512_maskz_loadu_ps(km, h);
        s0 = _mm512_mul_ps(hm, _mm512_maskz_loadu_ps(km, a0));
        s1 = _mm512_mul_ps(hm, _mm512_maskz_loadu_ps(km, a1));
    }
    const __m256 y0 = _mm256_add_ps(_mm512_castps512_ps256(s0), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s0), 1)));
    const __m256 y1 = _mm256_add_ps(_mm512_castps512_ps256(s1), _mm256_castpd_ps(_mm512_extractf64x4_pd(_mm512_castps_pd(s1), 1)));
    const __m128 lo = _mm_add_ps(_mm256_castps256_ps128(y0), _mm256_extractf128_ps(y0, 1));
    const __m128 hi = _mm_add_ps(_mm256_castps256_ps128(y1), _mm256_extractf128_ps(y1, 1));
    const __m128 t0 = _mm_unpacklo_ps(lo, hi), t1 = _mm_unpackhi_ps(lo, hi);
    const __m128 s = _mm_add_ps(t0, t1);
    _mm_storel_pi(reinterpret_cast<__m64*>(out), _mm_add_ps(s, _mm_movehl_ps(s, s)));
}

// Multiply 8 interleaved complex floats: out[k] = (inv ? conj(z[k]) : z[k]) * w[k]
__attribute__((target("avx512f,avx512vl,fma"))) inline void cmul8Avx512(const float* z, const float* w, float* out, bool inv) {
    __m512 zv = _mm512_loadu_ps(z);
    if (inv) zv = _mm512_castsi512_ps(_mm512_xor_si512(_mm512_castps_si512(zv), _mm512_set1_epi64((long long)0x8000000000000000ULL)));
    const __m512 wv = _mm512_loadu_ps(w);
    const __m512 zr = _mm512_moveldup_ps(zv);
    const __m512 zi = _mm512_movehdup_ps(zv);
    const __m512 ws = _mm512_permute_ps(wv, 0xB1);
    _mm512_storeu_ps(out, _mm512_fmaddsub_ps(zr, wv, _mm512_mul_ps(zi, ws)));
}
#endif

// out[k] = sum_i h[i] * a[k][i], k < 4
inline void dot4(const float* h, const float* a0, const float* a1, const float* a2, const float* a3, int n, float* out) {
#if defined(DVBS_NEON)
    float32x4_t s0 = vdupq_n_f32(0), s1 = s0, s2 = s0, s3 = s0, t0 = s0, t1 = s0, t2 = s0, t3 = s0;
    for (int i = 0; i < n; i += 8) {
        const float32x4_t ha = vld1q_f32(h + i), hb = vld1q_f32(h + i + 4);
        s0 = vfmaq_f32(s0, ha, vld1q_f32(a0 + i)); t0 = vfmaq_f32(t0, hb, vld1q_f32(a0 + i + 4));
        s1 = vfmaq_f32(s1, ha, vld1q_f32(a1 + i)); t1 = vfmaq_f32(t1, hb, vld1q_f32(a1 + i + 4));
        s2 = vfmaq_f32(s2, ha, vld1q_f32(a2 + i)); t2 = vfmaq_f32(t2, hb, vld1q_f32(a2 + i + 4));
        s3 = vfmaq_f32(s3, ha, vld1q_f32(a3 + i)); t3 = vfmaq_f32(t3, hb, vld1q_f32(a3 + i + 4));
    }
    out[0] = vaddvq_f32(vaddq_f32(s0, t0)); out[1] = vaddvq_f32(vaddq_f32(s1, t1));
    out[2] = vaddvq_f32(vaddq_f32(s2, t2)); out[3] = vaddvq_f32(vaddq_f32(s3, t3));
#elif defined(DVBS_SSE2)
    __m128 s0 = _mm_setzero_ps(), s1 = s0, s2 = s0, s3 = s0;
    for (int i = 0; i < n; i += 4) {
        const __m128 hv = _mm_loadu_ps(h + i);
        s0 = _mm_add_ps(s0, _mm_mul_ps(hv, _mm_loadu_ps(a0 + i)));
        s1 = _mm_add_ps(s1, _mm_mul_ps(hv, _mm_loadu_ps(a1 + i)));
        s2 = _mm_add_ps(s2, _mm_mul_ps(hv, _mm_loadu_ps(a2 + i)));
        s3 = _mm_add_ps(s3, _mm_mul_ps(hv, _mm_loadu_ps(a3 + i)));
    }
    auto hsum = [](__m128 v) { float f[4]; _mm_storeu_ps(f, v); return (f[0] + f[2]) + (f[1] + f[3]); };
    out[0] = hsum(s0); out[1] = hsum(s1); out[2] = hsum(s2); out[3] = hsum(s3);
#else
    const float* a[4] = {a0, a1, a2, a3};
    for (int k = 0; k < 4; k++) {
        float acc[8] = {};
        for (int i = 0; i < n; i += 8)
            for (int j = 0; j < 8; j++) acc[j] += h[i + j] * a[k][i + j];
        out[k] = ((acc[0] + acc[4]) + (acc[1] + acc[5])) + ((acc[2] + acc[6]) + (acc[3] + acc[7]));
    }
#endif
}

// out[k] = sum_i h[i] * a[k][i], k < 2
inline void dot2(const float* h, const float* a0, const float* a1, int n, float* out) {
#if defined(DVBS_NEON)
    float32x4_t s0 = vdupq_n_f32(0), s1 = s0, t0 = s0, t1 = s0;
    for (int i = 0; i < n; i += 8) {
        const float32x4_t ha = vld1q_f32(h + i), hb = vld1q_f32(h + i + 4);
        s0 = vfmaq_f32(s0, ha, vld1q_f32(a0 + i)); t0 = vfmaq_f32(t0, hb, vld1q_f32(a0 + i + 4));
        s1 = vfmaq_f32(s1, ha, vld1q_f32(a1 + i)); t1 = vfmaq_f32(t1, hb, vld1q_f32(a1 + i + 4));
    }
    out[0] = vaddvq_f32(vaddq_f32(s0, t0)); out[1] = vaddvq_f32(vaddq_f32(s1, t1));
#elif defined(DVBS_SSE2)
    __m128 s0 = _mm_setzero_ps(), s1 = s0;
    for (int i = 0; i < n; i += 4) {
        const __m128 hv = _mm_loadu_ps(h + i);
        s0 = _mm_add_ps(s0, _mm_mul_ps(hv, _mm_loadu_ps(a0 + i)));
        s1 = _mm_add_ps(s1, _mm_mul_ps(hv, _mm_loadu_ps(a1 + i)));
    }
    auto hsum = [](__m128 v) { float f[4]; _mm_storeu_ps(f, v); return (f[0] + f[2]) + (f[1] + f[3]); };
    out[0] = hsum(s0); out[1] = hsum(s1);
#else
    const float* a[2] = {a0, a1};
    for (int k = 0; k < 2; k++) {
        float acc[8] = {};
        for (int i = 0; i < n; i += 8)
            for (int j = 0; j < 8; j++) acc[j] += h[i + j] * a[k][i + j];
        out[k] = ((acc[0] + acc[4]) + (acc[1] + acc[5])) + ((acc[2] + acc[6]) + (acc[3] + acc[7]));
    }
#endif
}

} // namespace dvbs
} // namespace dect2
