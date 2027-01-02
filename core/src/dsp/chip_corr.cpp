// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/chip_corr.h"
#include "dect2/dsp/simd.h"

namespace dect2::dsp {

DECT2_SIMD_BODY void dotConjBody(const float* xr, const float* xi, const float* cr, const float* ci, int n, float* out) {
    Vec8f a{}, b{}, r, i, u, v;
    for (int k = 0; k < n; k += 8) {
        DECT2_VEC_LOAD(r, xr + k); DECT2_VEC_LOAD(i, xi + k); DECT2_VEC_LOAD(u, cr + k); DECT2_VEC_LOAD(v, ci + k);
        a += r * u + i * v;
        b += i * u - r * v;
    }
    float sa[8], sb[8];
    DECT2_VEC_STORE(sa, a); DECT2_VEC_STORE(sb, b);
    out[0] = out[1] = 0;
    for (int l = 0; l < 8; l++) { out[0] += sa[l]; out[1] += sb[l]; }
}
DECT2_AVX2_DISPATCH(void, dotConj, (const float* xr, const float* xi, const float* cr, const float* ci, int n, float* out), (xr, xi, cr, ci, n, out))

}  // namespace dect2::dsp
