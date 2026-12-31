// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See xband_kernels.h.
#include "dect2/xband/xband_kernels.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fast_sincos.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#if defined(DECT2_X86_DISPATCH)
#include <immintrin.h>
#elif defined(__x86_64__)
#include <emmintrin.h>
#elif defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace dect2::xband {

// The loops are in xband_kernels_body.h, included once for each kind of eight-lane value: two 128-bit vectors, or one of AVX2. One body over
// Vec8f with DECT2_AVX2_DISPATCH, the usual way, took 1.55 times longer a symbol in the 128-bit copy with GCC 16 (it keeps a Vec8f in memory).

// ---- eight lanes in two 128-bit vectors ----------------------------------------------------------------------------------------
namespace base {
#define XB_FN static inline __attribute__((always_inline))
typedef float V4 __attribute__((vector_size(16)));
typedef int32_t I4 __attribute__((vector_size(16)));
struct F { V4 a, b; };
#if defined(__clang__)
#define XB_SHUFFLE(x, y, i, j, k, l) __builtin_shufflevector(x, y, i, j, k, l)
#else
#define XB_SHUFFLE(x, y, i, j, k, l) __builtin_shuffle(x, y, I4{i, j, k, l})
#endif
XB_FN V4 madd4(V4 x, V4 y, V4 z) {
#if defined(__aarch64__)
    return (V4)vfmaq_f32((float32x4_t)z, (float32x4_t)x, (float32x4_t)y);
#else
    return x * y + z;
#endif
}
XB_FN V4 nmadd4(V4 x, V4 y, V4 z) {
#if defined(__aarch64__)
    return (V4)vfmsq_f32((float32x4_t)z, (float32x4_t)x, (float32x4_t)y);
#else
    return z - x * y;
#endif
}
XB_FN V4 root4(V4 x) {
#if defined(__x86_64__)
    return (V4)_mm_sqrt_ps((__m128)x);
#elif defined(__aarch64__)
    return (V4)vsqrtq_f32((float32x4_t)x);
#else
    for (int k = 0; k < 4; k++) x[k] = std::sqrt(x[k]);
    return x;
#endif
}
XB_FN F load(const float* p) { F r; std::memcpy(&r.a, p, 16); std::memcpy(&r.b, p + 4, 16); return r; }
XB_FN void store(float* p, F x) { std::memcpy(p, &x.a, 16); std::memcpy(p + 4, &x.b, 16); }
XB_FN F all(float v) { const V4 x = {v, v, v, v}; return {x, x}; }
XB_FN F ramp(float v, float d) { return {V4{v, v + d, v + 2 * d, v + 3 * d}, V4{v + 4 * d, v + 5 * d, v + 6 * d, v + 7 * d}}; }
XB_FN F add(F x, F y) { return {x.a + y.a, x.b + y.b}; }
XB_FN F sub(F x, F y) { return {x.a - y.a, x.b - y.b}; }
XB_FN F mul(F x, F y) { return {x.a * y.a, x.b * y.b}; }
XB_FN F madd(F x, F y, F z) { return {madd4(x.a, y.a, z.a), madd4(x.b, y.b, z.b)}; }       // x * y + z
XB_FN F nmadd(F x, F y, F z) { return {nmadd4(x.a, y.a, z.a), nmadd4(x.b, y.b, z.b)}; }    // z - x * y
XB_FN F least(F x, F y) { return {x.a < y.a ? x.a : y.a, x.b < y.b ? x.b : y.b}; }
XB_FN F most(F x, F y) { return {x.a > y.a ? x.a : y.a, x.b > y.b ? x.b : y.b}; }
XB_FN F size(F x) { const I4 m = {0x7FFFFFFF, 0x7FFFFFFF, 0x7FFFFFFF, 0x7FFFFFFF}; return {(V4)((I4)x.a & m), (V4)((I4)x.b & m)}; }
XB_FN F signOf(F s, F x) { const I4 m = {INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN}; return {(V4)((I4)x.a ^ ((I4)s.a & m)), (V4)((I4)x.b ^ ((I4)s.b & m))}; }   // x with the sign of s on it
XB_FN F root(F x) { return {root4(x.a), root4(x.b)}; }
XB_FN F fold(F x, F y) { return {x.a + x.b, y.a + y.b}; }
// [r0 i0 r1 i1] sums of two such halves -> one pair for each of x and y, in both halves
XB_FN F pairSum(F x, F y) {
    return {XB_SHUFFLE(x.a, y.a, 0, 1, 4, 5) + XB_SHUFFLE(x.a, y.a, 2, 3, 6, 7), XB_SHUFFLE(x.b, y.b, 0, 1, 4, 5) + XB_SHUFFLE(x.b, y.b, 2, 3, 6, 7)};
}
XB_FN F evens(F x, F y) { return {XB_SHUFFLE(x.a, y.a, 0, 2, 4, 6), XB_SHUFFLE(x.b, y.b, 0, 2, 4, 6)}; }
XB_FN F odds(F x, F y) { return {XB_SHUFFLE(x.a, y.a, 1, 3, 5, 7), XB_SHUFFLE(x.b, y.b, 1, 3, 5, 7)}; }
XB_FN F shiftIn(F before, F x) { return {XB_SHUFFLE(before.b, x.a, 3, 4, 5, 6), XB_SHUFFLE(x.a, x.b, 3, 4, 5, 6)}; }   // the last lane of before, then x without its last
XB_FN void sums(F p, F q, F r, F s, float* out) {
    const V4 a = p.a + p.b, b = q.a + q.b, c = r.a + r.b, d = s.a + s.b;
    const V4 ab = XB_SHUFFLE(a, b, 0, 1, 4, 5) + XB_SHUFFLE(a, b, 2, 3, 6, 7), cd = XB_SHUFFLE(c, d, 0, 1, 4, 5) + XB_SHUFFLE(c, d, 2, 3, 6, 7);
    const V4 v = XB_SHUFFLE(ab, cd, 0, 2, 4, 6) + XB_SHUFFLE(ab, cd, 1, 3, 5, 7);
    std::memcpy(out, &v, 16);
}
#include "xband_kernels_body.h"
#undef XB_FN
} // namespace base

#if defined(DECT2_X86_DISPATCH)
namespace avx2 {
#define XB_FN DECT2_AVX2_TARGET static inline __attribute__((always_inline))
typedef __m256 F;
XB_FN F load(const float* p) { return _mm256_loadu_ps(p); }
XB_FN void store(float* p, F x) { _mm256_storeu_ps(p, x); }
XB_FN F all(float v) { return _mm256_set1_ps(v); }
XB_FN F ramp(float v, float d) { return _mm256_setr_ps(v, v + d, v + 2 * d, v + 3 * d, v + 4 * d, v + 5 * d, v + 6 * d, v + 7 * d); }
XB_FN F add(F x, F y) { return _mm256_add_ps(x, y); }
XB_FN F sub(F x, F y) { return _mm256_sub_ps(x, y); }
XB_FN F mul(F x, F y) { return _mm256_mul_ps(x, y); }
XB_FN F madd(F x, F y, F z) { return _mm256_fmadd_ps(x, y, z); }
XB_FN F nmadd(F x, F y, F z) { return _mm256_fnmadd_ps(x, y, z); }
XB_FN F least(F x, F y) { return _mm256_min_ps(x, y); }
XB_FN F most(F x, F y) { return _mm256_max_ps(x, y); }
XB_FN F size(F x) { return _mm256_andnot_ps(_mm256_set1_ps(-0.f), x); }
XB_FN F signOf(F s, F x) { return _mm256_xor_ps(x, _mm256_and_ps(s, _mm256_set1_ps(-0.f))); }
XB_FN F root(F x) { return _mm256_sqrt_ps(x); }
XB_FN F fold(F x, F y) { return _mm256_add_ps(_mm256_permute2f128_ps(x, y, 0x20), _mm256_permute2f128_ps(x, y, 0x31)); }
XB_FN F pairSum(F x, F y) { return _mm256_add_ps(_mm256_shuffle_ps(x, y, 0x44), _mm256_shuffle_ps(x, y, 0xEE)); }
XB_FN F evens(F x, F y) { return _mm256_shuffle_ps(x, y, 0x88); }
XB_FN F odds(F x, F y) { return _mm256_shuffle_ps(x, y, 0xDD); }
XB_FN F shiftIn(F before, F x) {
    const __m256 t = _mm256_permute2f128_ps(before, x, 0x21);
    return _mm256_castsi256_ps(_mm256_alignr_epi8(_mm256_castps_si256(x), _mm256_castps_si256(t), 12));
}
XB_FN void sums(F p, F q, F r, F s, float* out) {
    const __m256 v = _mm256_hadd_ps(_mm256_hadd_ps(p, q), _mm256_hadd_ps(r, s));
    _mm_storeu_ps(out, _mm_add_ps(_mm256_castps256_ps128(v), _mm256_extractf128_ps(v, 1)));
}
#include "xband_kernels_body.h"
#undef XB_FN
} // namespace avx2
DECT2_AVX2_TARGET static size_t trackAvx2(TrackState& t, const dsp::StrobeBank& b, const cf32* x, size_t len, float* I, float* Q) { return avx2::track(t, b, x, len, I, Q); }
#endif

size_t trackSymbols(TrackState& t, const dsp::StrobeBank& bank, const cf32* x, size_t len, float* I, float* Q) {
#if defined(DECT2_X86_DISPATCH)
    if (cpuHasAvx2()) return trackAvx2(t, bank, x, len, I, Q);
#endif
    return base::track(t, bank, x, len, I, Q);
}

// ---- the mixer ---------------------------------------------------------------------------------------------------------------------
#if defined(DECT2_X86_DISPATCH)
DECT2_AVX2_TARGET static inline __attribute__((always_inline)) __m256 turn4(__m256 a, __m256 b) {   // four complex products
    return _mm256_fmaddsub_ps(a, _mm256_moveldup_ps(b), _mm256_mul_ps(_mm256_permute_ps(a, 0xB1), _mm256_movehdup_ps(b)));
}
DECT2_AVX2_TARGET static void mixAvx2(dsp::BlockMixer& m, const cf32* x, size_t n, cf32* y) {
    constexpr int K = dsp::BlockMixer::kMix;
    float w[2 * K];   // the table as re, im pairs
    for (int k = 0; k < K; k++) { w[2 * k] = m.tr[k]; w[2 * k + 1] = m.ti[k]; }
    size_t i = 0;
    for (; i + K <= n; i += K) {
        const float c = (float)std::cos(m.ph), s = (float)std::sin(m.ph);
        const __m256 start = _mm256_setr_ps(c, s, c, s, c, s, c, s);
        const float* a = reinterpret_cast<const float*>(x + i);
        float* o = reinterpret_cast<float*>(y + i);
        for (int k = 0; k < 2 * K; k += 8) _mm256_storeu_ps(o + k, turn4(_mm256_loadu_ps(a + k), turn4(_mm256_loadu_ps(w + k), start)));
        m.ph = std::remainder(m.ph + m.step * K, 2 * math::kPi);
    }
    if (i < n) m.mix(x + i, n - i, y + i);
}
#endif
void mixBlock(dsp::BlockMixer& m, const cf32* x, size_t n, cf32* y) {
#if defined(DECT2_X86_DISPATCH)
    if (cpuHasAvx2()) { mixAvx2(m, x, n, y); return; }
#endif
    m.mix(x, n, y);
}

// ---- soft bits ---------------------------------------------------------------------------------------------------------------------
DECT2_SIMD_BODY void softPairsBody(const float* a, float ga, const float* b, float gb, int limit, size_t n, int8_t* out) {
    const float top = (float)limit;
    const auto soft = [top](float v) __attribute__((always_inline)) {   // rounded as lround does: a half away from zero
        v = v > top ? top : v; v = v < -top ? -top : v;
        const int t = (int)v;
        const float f = v - (float)t;
        return (int8_t)(t + (f >= 0.5f) - (f <= -0.5f));
    };
    for (size_t k = 0; k < n; k++) { out[2 * k] = soft(a[k] * ga); out[2 * k + 1] = soft(b[k] * gb); }
}
DECT2_AVX2_DISPATCH(void, softPairs, (const float* a, float ga, const float* b, float gb, int limit, size_t n, int8_t* out), (a, ga, b, gb, limit, n, out))

} // namespace dect2::xband
