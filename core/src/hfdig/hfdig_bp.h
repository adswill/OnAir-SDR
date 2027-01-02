// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The LDPC decoders of FT8 / FT4 / FT2 and JS8 share this step: both codes are (174, k) with at most 88 checks of at most 7 bits.
#pragma once
#include "dect2/dsp/simd.h"
#include <cstdint>
#include <cstring>

namespace dect2 {
namespace bp {

// The check-node step of belief propagation (sum-product), all checks side by side: kBpLanes checks in a row of memory, one row per edge, so that the compiler does
// eight of them at once. The check-node products are prefix / suffix products (linear in the check degree); tanh / atanh come from the
// polynomials below, as exact as the library's expf / logf to one or two units in the last place.
constexpr int kBpLanes = 88, kBpDeg = 7;   // up to 88 checks of up to 7 bits

typedef int32_t Vec8i __attribute__((vector_size(32)));   // written out as vectors: no compiler has to find them in the loops
DECT2_SIMD_BODY void bpExp(Vec8f& x) {   // |x| <= 15
    const Vec8i neg = x < 0.f;
    const Vec8i hb = (neg & (int32_t)0x80000000) | 0x3F000000;   // 0.5 with the sign of x
    Vec8f h; std::memcpy(&h, &hb, sizeof h);
    const Vec8i n = __builtin_convertvector(x * 1.44269504f + h, Vec8i);
    const Vec8f f = __builtin_convertvector(n, Vec8f), r = (x - f * 0.693359375f) + f * 2.12194440e-4f;
    Vec8f p = r * 1.9875691500e-4f + 1.3981999507e-3f;
    p = p * r + 8.3334519073e-3f; p = p * r + 4.1665795894e-2f; p = p * r + 1.6666665459e-1f; p = p * r + 5.0000001201e-1f;
    const Vec8i bits = (n + 127) << 23;
    Vec8f two; std::memcpy(&two, &bits, sizeof two);
    x = (p * r * r + r + 1.f) * two;
}
DECT2_SIMD_BODY void bpLog(Vec8f& v) {   // normal positive numbers
    Vec8i i; std::memcpy(&i, &v, sizeof i);
    const Vec8i e = (i - 0x3F3504F3) >> 23;   // the mantissa within sqrt(1/2) .. sqrt(2)
    i -= e << 23;
    Vec8f m; std::memcpy(&m, &i, sizeof m);
    const Vec8f x = m - 1.f, z = x * x, f = __builtin_convertvector(e, Vec8f);
    Vec8f p = x * 7.0376836292e-2f - 1.1514610310e-1f;
    p = p * x + 1.1676998740e-1f; p = p * x - 1.2420140846e-1f; p = p * x + 1.4249322787e-1f;
    p = p * x - 1.6668057665e-1f; p = p * x + 2.0000714765e-1f; p = p * x - 2.4999993993e-1f; p = p * x + 3.3333331174e-1f;
    v = x + (p * x * z - f * 2.12194440e-4f - 0.5f * z) + f * 0.693359375f;
}
DECT2_SIMD_BODY void bpClip(Vec8f& v, float lim) {   // to +-lim
    const Vec8f top = Vec8f{} + lim;
    Vec8i b, t, s = {};
    std::memcpy(&b, &v, sizeof b); std::memcpy(&t, &top, sizeof t);
    s = b & (int32_t)0x80000000; b &= 0x7FFFFFFF;   // of positive floats the larger one is the larger integer too
    const Vec8i over = b > t;
    b = ((over & t) | (~over & b)) | s;
    std::memcpy(&v, &b, sizeof v);
}

// zg: the soft value of each edge's codeword bit; msg: the message of each edge, taken out and replaced by the new one
DECT2_SIMD_BODY void bpChecksBody(const float* __restrict zg, const float* __restrict used, float* __restrict msg) {
    static_assert(kBpLanes % 8 == 0, "whole vectors");
    for (int m = 0; m < kBpLanes; m += 8) {
        Vec8f t[kBpDeg], suf[kBpDeg + 1];
        for (int k = 0; k < kBpDeg; k++) {
            Vec8f z, g, u;
            DECT2_VEC_LOAD(z, zg + k * kBpLanes + m); DECT2_VEC_LOAD(g, msg + k * kBpLanes + m); DECT2_VEC_LOAD(u, used + k * kBpLanes + m);
            Vec8f e = z - g;
            bpClip(e, 15.f);
            e = -e;
            bpExp(e);   // tanh(-x / 2)
            t[k] = (e - 1.f) / (e + 1.f) * u + (1.f - u);
        }
        suf[kBpDeg] = Vec8f{} + 1.f;
        for (int k = kBpDeg - 1; k >= 0; k--) suf[k] = suf[k + 1] * t[k];
        Vec8f pre = suf[kBpDeg];
        for (int k = 0; k < kBpDeg; k++) {
            Vec8f p = pre * suf[k + 1];
            pre = pre * t[k];
            bpClip(p, 0.999999f);
            p = (1.f + p) / (1.f - p);
            bpLog(p);
            p = -p;   // -2 atanh(p)
            DECT2_VEC_STORE(msg + k * kBpLanes + m, p);
        }
    }
}
DECT2_AVX2_DISPATCH(inline void, bpChecks, (const float* zg, const float* used, float* msg), (zg, used, msg))

} // namespace bp
} // namespace dect2
