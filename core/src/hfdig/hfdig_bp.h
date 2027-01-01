// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The LDPC decoders of FT8 / FT4 / FT2 and JS8 share this step: both codes are (174, k) with at most 88 checks of at most 7 bits.
#pragma once
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cstring>

namespace dect2 {
namespace bp {

// The check-node step of belief propagation (sum-product), all checks side by side: kBpLanes checks in a row of memory, one row per edge, so that the compiler does
// eight of them at once. The check-node products are prefix / suffix products (linear in the check degree); tanh / atanh come from the
// polynomials below, as exact as the library's expf / logf to one or two units in the last place.
constexpr int kBpLanes = 88, kBpDeg = 7;   // up to 88 checks of up to 7 bits

DECT2_SIMD_BODY float bpExp(float x) {   // |x| <= 15
    const int n = (int)(x * 1.44269504f + (x < 0 ? -0.5f : 0.5f));
    const float f = (float)n, r = (x - f * 0.693359375f) + f * 2.12194440e-4f;
    float p = 1.9875691500e-4f;
    p = p * r + 1.3981999507e-3f; p = p * r + 8.3334519073e-3f; p = p * r + 4.1665795894e-2f; p = p * r + 1.6666665459e-1f; p = p * r + 5.0000001201e-1f;
    const int bits = (n + 127) << 23;
    float two; std::memcpy(&two, &bits, 4);
    return (p * r * r + r + 1.f) * two;
}
DECT2_SIMD_BODY float bpLog(float v) {   // normal positive numbers
    int i; std::memcpy(&i, &v, 4);
    const int e = (i - 0x3F3504F3) >> 23;   // the mantissa within sqrt(1/2) .. sqrt(2)
    i -= e * (1 << 23);
    float m; std::memcpy(&m, &i, 4);
    const float x = m - 1.f, z = x * x, f = (float)e;
    float p = 7.0376836292e-2f;
    p = p * x - 1.1514610310e-1f; p = p * x + 1.1676998740e-1f; p = p * x - 1.2420140846e-1f; p = p * x + 1.4249322787e-1f;
    p = p * x - 1.6668057665e-1f; p = p * x + 2.0000714765e-1f; p = p * x - 2.4999993993e-1f; p = p * x + 3.3333331174e-1f;
    return x + (p * x * z - f * 2.12194440e-4f - 0.5f * z) + f * 0.693359375f;
}

// zg: the soft value of each edge's codeword bit; msg: the message of each edge, taken out and replaced by the new one
DECT2_SIMD_BODY void bpChecksBody(const float* __restrict zg, const float* __restrict used, float* __restrict msg) {
    float t[kBpDeg][kBpLanes], pre[kBpDeg + 1][kBpLanes], suf[kBpDeg + 1][kBpLanes];
    for (int k = 0; k < kBpDeg; k++) {
        const float* z = zg + k * kBpLanes; const float* g = msg + k * kBpLanes; const float* u = used + k * kBpLanes;
        for (int m = 0; m < kBpLanes; m++) {
            const float e = bpExp(-std::max(-15.f, std::min(15.f, z[m] - g[m])));   // tanh(-x / 2)
            t[k][m] = (e - 1.f) / (e + 1.f) * u[m] + (1.f - u[m]);
        }
    }
    for (int m = 0; m < kBpLanes; m++) pre[0][m] = suf[kBpDeg][m] = 1.f;
    for (int k = 0; k < kBpDeg; k++) for (int m = 0; m < kBpLanes; m++) pre[k + 1][m] = pre[k][m] * t[k][m];
    for (int k = kBpDeg - 1; k >= 0; k--) for (int m = 0; m < kBpLanes; m++) suf[k][m] = suf[k + 1][m] * t[k][m];
    for (int k = 0; k < kBpDeg; k++) {
        float* g = msg + k * kBpLanes;
        for (int m = 0; m < kBpLanes; m++) {
            const float p = std::max(-0.999999f, std::min(0.999999f, pre[k][m] * suf[k + 1][m]));
            g[m] = -bpLog((1.f + p) / (1.f - p));   // -2 atanh(p)
        }
    }
}
DECT2_AVX2_DISPATCH(inline void, bpChecks, (const float* zg, const float* used, float* msg), (zg, used, msg))

} // namespace bp
} // namespace dect2
