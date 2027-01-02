// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The output stage of the TV test transmitters (DTMB, CMMB): a planar stream of symbols or samples read at any rate through a table of pulses,
// and noise from a pool. NEON where it exists, else plain loops with independent accumulators that the compiler can vectorise (float sums are
// not reassociated by default, so one accumulator would be serial).
#pragma once
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#endif

namespace dect2::dsp {

using cf32 = std::complex<float>;

// sr = sum_t re[t] h[t], si = sum_t im[t] h[t] for t < n; n is a multiple of 8 or the arrays carry zeros up to the next multiple of 8
DECT2_SIMD_BODY void dotRI(const float* re, const float* im, const float* h, int n, float& sr, float& si) {
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
    float32x4_t a0 = vdupq_n_f32(0), a1 = a0, b0 = a0, b1 = a0;
    for (int t = 0; t < n; t += 8) {
        const float32x4_t h0 = vld1q_f32(h + t), h1 = vld1q_f32(h + t + 4);
        a0 = vfmaq_f32(a0, vld1q_f32(re + t), h0); a1 = vfmaq_f32(a1, vld1q_f32(re + t + 4), h1);
        b0 = vfmaq_f32(b0, vld1q_f32(im + t), h0); b1 = vfmaq_f32(b1, vld1q_f32(im + t + 4), h1);
    }
    sr = vaddvq_f32(vaddq_f32(a0, a1));
    si = vaddvq_f32(vaddq_f32(b0, b1));
#else
    float ar[8] = {0, 0, 0, 0, 0, 0, 0, 0}, ai[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    for (int t = 0; t < n; t += 8)
        for (int j = 0; j < 8; j++) { ar[j] += re[t + j] * h[t + j]; ai[j] += im[t + j] * h[t + j]; }
    sr = ((ar[0] + ar[4]) + (ar[1] + ar[5])) + ((ar[2] + ar[6]) + (ar[3] + ar[7]));
    si = ((ai[0] + ai[4]) + (ai[1] + ai[5])) + ((ai[2] + ai[6]) + (ai[3] + ai[7]));
#endif
}

// n output samples: at: where the pulse of each begins in re / im; row: where its taps begin in the table
DECT2_SIMD_BODY void pulseSumsBody(const float* re, const float* im, const float* table, const int* at, const int* row, int taps, size_t n, float* out) {
    for (size_t i = 0; i < n; i++) dotRI(re + at[i], im + at[i], table + row[i], taps, out[2 * i], out[2 * i + 1]);
}
DECT2_AVX2_DISPATCH(inline void, pulseSums, (const float* re, const float* im, const float* table, const int* at, const int* row, int taps, size_t n, float* out),
                    (re, im, table, at, row, taps, n, out))

// The next len <= kPulseRun output samples of a stream. re, im: its samples from index base on, as far as half + 2 past the last output; table:
// phases rows of 2 * half taps; tau: the position of the next output in the stream, step: how far it moves. Before index base lies silence.
constexpr size_t kPulseRun = 256;
inline void pulseRun(const std::vector<float>& re, const std::vector<float>& im, int64_t base, const std::vector<float>& table, int phases, int half,
                     double& tau, double step, cf32* out, size_t len) {
    int at[kPulseRun], row[kPulseRun];
    const int taps = 2 * half;
    size_t front = 0;   // the outputs at the very start whose pulse reaches before the first sample
    for (size_t i = 0; i < len; i++) {
        const int64_t i0 = ifloor(tau);
        at[i] = (int)(i0 - half + 1 - base);
        row[i] = std::min((int)iround((tau - (double)i0) * phases), phases - 1) * taps;
        if (at[i] < 0) front = i + 1;
        tau += step;
    }
    for (size_t i = 0; i < front; i++) {
        float ar = 0.f, ai = 0.f;
        const float* w = &table[(size_t)row[i]];
        for (int k = std::max(0, -at[i]); k < taps; k++) { ar += w[k] * re[(size_t)(at[i] + k)]; ai += w[k] * im[(size_t)(at[i] + k)]; }
        out[i] = cf32(ar, ai);
    }
    pulseSums(re.data(), im.data(), table.data(), at + front, row + front, taps, len - front, reinterpret_cast<float*>(out + front));
}

// adds g times the pool of noise, read from `start` on and round its end
inline void addNoise(cf32* out, size_t n, const std::vector<cf32>& pool, size_t start, float g) {
    const size_t m = std::min(n, pool.size() - start);
    for (size_t k = 0; k < m; k++) out[k] += g * pool[start + k];
    for (size_t k = m; k < n; k++) out[k] += g * pool[k - m];
}

} // namespace dect2::dsp
