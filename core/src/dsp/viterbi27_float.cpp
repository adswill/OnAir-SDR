// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/viterbi27_float.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cstring>

namespace dect2::dsp {

K7Signs::K7Signs(const uint32_t* poly, int count, float one) : n(count) {
    for (int i = 0; i < 3; i++) for (int x = 0; x < 2; x++) for (int ns = 0; ns < 64; ns++) {
        const uint32_t reg = (uint32_t)(ns >> 5) << 6 | (uint32_t)(ns & 31) << 1 | (uint32_t)x;
        sg[i][x][ns] = i < count ? (__builtin_parity(reg & poly[i]) ? one : -one) : 0.f;
    }
}

namespace {
typedef int32_t Vec8i __attribute__((vector_size(32)));
typedef uint8_t Vec8b __attribute__((vector_size(8)));

DECT2_SIMD_BODY Vec8f pick(const Vec8i& up, const Vec8f& a, const Vec8f& b) {   // up: a, else b
    Vec8i x, y; std::memcpy(&x, &a, sizeof x); std::memcpy(&y, &b, sizeof y);
    x = (x & up) | (y & ~up);
    Vec8f r; std::memcpy(&r, &x, sizeof r);
    return r;
}

// the metrics of the even and of the odd old states, apart
DECT2_SIMD_BODY void split(const float* pm, float* even, float* odd) {
    for (int g = 0; g < 4; g++) {
#if defined(__clang__) || __GNUC__ >= 12
        Vec8f a, b;
        DECT2_VEC_LOAD(a, pm + 16 * g); DECT2_VEC_LOAD(b, pm + 16 * g + 8);
        const Vec8f e = __builtin_shufflevector(a, b, 0, 2, 4, 6, 8, 10, 12, 14), o = __builtin_shufflevector(a, b, 1, 3, 5, 7, 9, 11, 13, 15);
        DECT2_VEC_STORE(even + 8 * g, e); DECT2_VEC_STORE(odd + 8 * g, o);
#else
        for (int l = 0; l < 8; l++) { even[8 * g + l] = pm[16 * g + 2 * l]; odd[8 * g + l] = pm[16 * g + 2 * l + 1]; }
#endif
    }
}

DECT2_SIMD_BODY void k7RunBody(const K7Signs& s, const float* soft, size_t steps, float* pm, uint8_t* dec, float limit) {
    const int n = s.n;
    alignas(32) float old[2][32];
    for (size_t t = 0; t < steps; t++, soft += n, dec += 64) {
        split(pm, old[0], old[1]);
        Vec8f out[8], best;
        for (int g = 0; g < 8; g++) {
            Vec8f m[2];
            for (int x = 0; x < 2; x++) {
                DECT2_VEC_LOAD(m[x], old[x] + 8 * (g & 3));
                for (int i = 0; i < n; i++) { Vec8f k; DECT2_VEC_LOAD(k, s.sg[i][x] + 8 * g); k *= soft[i]; m[x] += k; }
            }
            const Vec8i up = m[1] > m[0];
            out[g] = pick(up, m[1], m[0]);
            const Vec8b d = __builtin_convertvector(up & 1, Vec8b);
            std::memcpy(dec + 8 * g, &d, 8);
            if (g == 0) best = out[g];
            else { const Vec8i v = out[g] > best; best = pick(v, out[g], best); }
        }
        float top = best[0];
        for (int l = 1; l < 8; l++) top = std::max(top, best[l]);
        if (limit <= 0) for (Vec8f& v : out) v -= top;
        else if (top > limit) for (Vec8f& v : out) { const Vec8i live = v > -5e29f; v = pick(live, v - top, v); }
        for (int g = 0; g < 8; g++) DECT2_VEC_STORE(pm + 8 * g, out[g]);
    }
}
DECT2_AVX2_DISPATCH(void, k7Run, (const K7Signs& s, const float* soft, size_t steps, float* pm, uint8_t* dec, float limit), (s, soft, steps, pm, dec, limit))
}  // namespace

void k7Forward(const K7Signs& s, const float* soft, size_t steps, float* pm, uint8_t* dec, float limit) { k7Run(s, soft, steps, pm, dec, limit); }

} // namespace dect2::dsp
