// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The loops of the DVB-T receiver's channel estimate, each compiled for the baseline and for AVX2 (dect2/dsp/simd.h). Real and imaginary parts
// in rows of their own: a filter runs over a row of outputs, tap by tap, so nothing is summed across the lanes and every output is the same sum
// in the same order as in the plain loop. Checked against plain code in tests/dvbt/test_dvbt_simd.cpp.
#pragma once
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <vector>

namespace dect2::dvbt {

// (yr, yi)[m] = sum over i < taps of w[i] (xr, xi)[m + i], for m < n; w: real and imaginary part side by side
DECT2_SIMD_BODY void firRowBody(const float* __restrict xr, const float* __restrict xi, const float* __restrict w, int taps, float* __restrict yr, float* __restrict yi, int n) {
    int m = 0;
    for (; m + 16 <= n; m += 16) {
        Vec8f r0{}, r1{}, i0{}, i1{};
        for (int i = 0; i < taps; i++) {
            Vec8f a0, a1, b0, b1;
            DECT2_VEC_LOAD(a0, xr + m + i); DECT2_VEC_LOAD(a1, xr + m + i + 8); DECT2_VEC_LOAD(b0, xi + m + i); DECT2_VEC_LOAD(b1, xi + m + i + 8);
            const float u = w[2 * i], v = w[2 * i + 1];
            r0 += a0 * u; r1 += a1 * u; i0 += b0 * u; i1 += b1 * u;
            r0 -= b0 * v; r1 -= b1 * v; i0 += a0 * v; i1 += a1 * v;
        }
        DECT2_VEC_STORE(yr + m, r0); DECT2_VEC_STORE(yr + m + 8, r1); DECT2_VEC_STORE(yi + m, i0); DECT2_VEC_STORE(yi + m + 8, i1);
    }
    for (; m < n; m++) {
        float r = 0, q = 0;
        for (int i = 0; i < taps; i++) { const float u = w[2 * i], v = w[2 * i + 1]; r += xr[m + i] * u; q += xi[m + i] * u; r -= xi[m + i] * v; q += xr[m + i] * v; }
        yr[m] = r; yi[m] = q;
    }
}
DECT2_AVX2_DISPATCH(inline void, firRow, (const float* __restrict xr, const float* __restrict xi, const float* __restrict w, int taps, float* __restrict yr, float* __restrict yi, int n), (xr, xi, w, taps, yr, yi, n))

// (yr, yi)[m] = sum over i < rows of w[i] (xr[i], xi[i])[m], for m < n
DECT2_SIMD_BODY void rowSumBody(const float* const* xr, const float* const* xi, const float* __restrict w, int rows, float* __restrict yr, float* __restrict yi, int n) {
    int m = 0;
    for (; m + 16 <= n; m += 16) {
        Vec8f r0{}, r1{}, i0{}, i1{};
        for (int i = 0; i < rows; i++) {
            Vec8f a0, a1, b0, b1;
            DECT2_VEC_LOAD(a0, xr[i] + m); DECT2_VEC_LOAD(a1, xr[i] + m + 8); DECT2_VEC_LOAD(b0, xi[i] + m); DECT2_VEC_LOAD(b1, xi[i] + m + 8);
            const float u = w[2 * i], v = w[2 * i + 1];
            r0 += a0 * u; r1 += a1 * u; i0 += b0 * u; i1 += b1 * u;
            r0 -= b0 * v; r1 -= b1 * v; i0 += a0 * v; i1 += a1 * v;
        }
        DECT2_VEC_STORE(yr + m, r0); DECT2_VEC_STORE(yr + m + 8, r1); DECT2_VEC_STORE(yi + m, i0); DECT2_VEC_STORE(yi + m + 8, i1);
    }
    for (; m < n; m++) {
        float r = 0, q = 0;
        for (int i = 0; i < rows; i++) { const float u = w[2 * i], v = w[2 * i + 1]; r += xr[i][m] * u; q += xi[i][m] * u; r -= xi[i][m] * v; q += xr[i][m] * v; }
        yr[m] = r; yi[m] = q;
    }
}
DECT2_AVX2_DISPATCH(inline void, rowSum, (const float* const* xr, const float* const* xi, const float* __restrict w, int rows, float* __restrict yr, float* __restrict yi, int n), (xr, xi, w, rows, yr, yi, n))

// out[0] + j out[1] = sum over i < n of x[i] conj(y[i]); x, y: n real parts, then n imaginary parts
DECT2_SIMD_BODY void rowCorrBody(const float* x, const float* y, int n, float* out) {
    Vec8f r{}, q{};
    int i = 0;
    for (; i + 8 <= n; i += 8) {
        Vec8f a, b, c, d;
        DECT2_VEC_LOAD(a, x + i); DECT2_VEC_LOAD(b, x + n + i); DECT2_VEC_LOAD(c, y + i); DECT2_VEC_LOAD(d, y + n + i);
        r += a * c; q += b * c; r += b * d; q -= a * d;
    }
    float sr = 0, sq = 0;
    for (; i < n; i++) { sr += x[i] * y[i] + x[n + i] * y[n + i]; sq += x[n + i] * y[i] - x[i] * y[n + i]; }
    for (int l = 0; l < 8; l++) { sr += r[l]; sq += q[l]; }
    out[0] = sr; out[1] = sq;
}
DECT2_AVX2_DISPATCH(inline void, rowCorr, (const float* x, const float* y, int n, float* out), (x, y, n, out))

// sum over i < n of a[i] b[i]
DECT2_SIMD_BODY double dotRowBody(const double* a, const double* b, int n) {
    double s[16] = {};
    int i = 0;
    for (; i + 16 <= n; i += 16) for (int l = 0; l < 16; l++) s[l] += a[i + l] * b[i + l];
    double t = 0;
    for (; i < n; i++) t += a[i] * b[i];
    for (int l = 0; l < 16; l++) t += s[l];
    return t;
}
DECT2_AVX2_DISPATCH(inline double, dotRow, (const double* a, const double* b, int n), (a, b, n))

// One symbol's cells, all K carriers: cell and noise variance per real dimension from the channel h (with its error variance he), and the slow
// averages of received (pp) against expected (pq) power per carrier, of the carriers with data = 1 only: one that carries more than it should has
// an interferer on it, and its noise is raised by what is too much
struct CellRows { const float* y; const float* h; const float* he; const float* data; float* pp; float* pq; float* cnt; float* eq; float* n0; };
DECT2_SIMD_BODY void equaliseRowBody(const CellRows& c, float s2, bool watch, int n) {
    const float* __restrict y = c.y; const float* __restrict h = c.h; const float* __restrict he = c.he; const float* __restrict data = c.data;
    float* __restrict pp = c.pp; float* __restrict pq = c.pq; float* __restrict cnt = c.cnt; float* __restrict eq = c.eq; float* __restrict n0 = c.n0;
    const float s2h = 0.5f * s2;
    if (!watch) {
        for (int k = 0; k < n; k++) {
            const float yr = y[2 * k], yi = y[2 * k + 1], hr = h[2 * k], hi = h[2 * k + 1], h2 = hr * hr + hi * hi, r = 1.f / (h2 > 1e-9f ? h2 : 1e-9f);
            eq[2 * k] = (yr * hr + yi * hi) * r; eq[2 * k + 1] = (yi * hr - yr * hi) * r;
            n0[k] = (s2h + 0.5f * he[k]) * r;
        }
        return;
    }
    for (int k = 0; k < n; k++) {
        const float yr = y[2 * k], yi = y[2 * k + 1], hr = h[2 * k], hi = h[2 * k + 1], h2 = hr * hr + hi * hi, r = 1.f / (h2 > 1e-9f ? h2 : 1e-9f);
        eq[2 * k] = (yr * hr + yi * hi) * r; eq[2 * k + 1] = (yi * hr - yr * hi) * r;
        const float q = h2 + s2 + he[k], y2 = yr * yr + yi * yi, top = 40.f * q, p = y2 < top ? y2 : top;
        const float cn = cnt[k] + data[k], a1 = 1.f / (cn > 1.f ? cn : 1.f), a = (a1 > 1.f / 32 ? a1 : 1.f / 32) * data[k];
        const float ap = pp[k] + a * (p - pp[k]), aq = pq[k] + a * (q - pq[k]);
        pp[k] = ap; pq[k] = aq; cnt[k] = cn < 60000.f ? cn : 60000.f;
        const float more = cn >= 24.f ? ap - 1.6f * aq : 0.f, add = 0.5f * (ap - aq) * r;
        n0[k] = (s2h + 0.5f * he[k]) * r + (more > 0.f ? add : 0.f);
    }
}
DECT2_AVX2_DISPATCH(inline void, equaliseRow, (const CellRows& c, float s2, bool watch, int n), (c, s2, watch, n))

// The interpolation filters between the pilots: position p (0 .. 3 T - 3 carriers after the first of T pilots, 3 carriers apart) from the T
// pilots, x = A^-1 b with A[i][j] = r(3 (i - j)) + ridge (i = j) and b[i] = r(3 i - p); r(-m) = conj r(m). Out: conj x in w (T per position, real
// and imaginary part side by side) and the error variance r(0) - b^H A^-1 b. A is Toeplitz and Hermitian, so the filter of the mirrored position
// is the conjugate read backwards: only the first half is solved, all its positions side by side.
template <int T> struct PilotFilters {
    static constexpr int kPos = 3 * T - 2, kHalf = kPos / 2, kLanes = (kHalf + 7) / 8 * 8;
    using cd = std::complex<double>;
    // L: the lower triangle, column by column divided; the diagonal real
    DECT2_SIMD_BODY void solveBody(const double* lr, const double* li, double* __restrict xr, double* __restrict xi, double* __restrict e) {
        for (int i = 0; i < T; i++) {
            double* __restrict r = xr + i * kLanes; double* __restrict q = xi + i * kLanes;
            for (int k = 0; k < i; k++) {
                const double a = lr[i * T + k], b = li[i * T + k]; const double* __restrict u = xr + k * kLanes; const double* __restrict v = xi + k * kLanes;
                for (int l = 0; l < kLanes; l++) { r[l] -= a * u[l]; r[l] += b * v[l]; q[l] -= a * v[l]; q[l] -= b * u[l]; }
            }
            const double d = 1.0 / lr[i * T + i];
            for (int l = 0; l < kLanes; l++) { r[l] *= d; q[l] *= d; e[l] -= r[l] * r[l] + q[l] * q[l]; }
        }
        for (int i = T - 1; i >= 0; i--) {
            double* __restrict r = xr + i * kLanes; double* __restrict q = xi + i * kLanes;
            for (int k = i + 1; k < T; k++) {
                const double a = lr[k * T + i], b = li[k * T + i]; const double* __restrict u = xr + k * kLanes; const double* __restrict v = xi + k * kLanes;   // times conj L[k][i]
                for (int l = 0; l < kLanes; l++) { r[l] -= a * u[l]; r[l] -= b * v[l]; q[l] -= a * v[l]; q[l] += b * u[l]; }
            }
            const double d = 1.0 / lr[i * T + i];
            for (int l = 0; l < kLanes; l++) { r[l] *= d; q[l] *= d; }
        }
    }
    DECT2_AVX2_TARGET static void solveAvx2(const double* lr, const double* li, double* xr, double* xi, double* e) { solveBody(lr, li, xr, xi, e); }
    std::vector<double> lr = std::vector<double>((size_t)(T * T)), li = lr, xr = std::vector<double>((size_t)(T * kLanes)), xi = xr;
    void build(const cd* r, double ridge, std::vector<std::complex<float>>& w, std::vector<float>& err) {
        auto R = [&](int m) { return m >= 0 ? r[m] : std::conj(r[-m]); };
        for (int j = 0; j < T; j++) {
            double d = r[0].real() + ridge;
            for (int k = 0; k < j; k++) d -= lr[j * T + k] * lr[j * T + k] + li[j * T + k] * li[j * T + k];
            d = std::sqrt(std::max(d, 1e-12)); lr[j * T + j] = d; li[j * T + j] = 0;
            for (int i = j + 1; i < T; i++) {
                cd s = R(3 * (i - j));
                for (int k = 0; k < j; k++) s -= cd(lr[i * T + k], li[i * T + k]) * cd(lr[j * T + k], -li[j * T + k]);
                lr[i * T + j] = s.real() / d; li[i * T + j] = s.imag() / d;
            }
        }
        double e[kLanes];
        for (int l = 0; l < kLanes; l++) e[l] = r[0].real();
        for (int i = 0; i < T; i++) for (int l = 0; l < kLanes; l++) { const cd b = R(3 * i - std::min(l, kPos - 1)); xr[i * kLanes + l] = b.real(); xi[i * kLanes + l] = b.imag(); }
#ifdef DECT2_X86_DISPATCH
        if (cpuHasAvx2()) solveAvx2(lr.data(), li.data(), xr.data(), xi.data(), e); else
#endif
        solveBody(lr.data(), li.data(), xr.data(), xi.data(), e);
        w.resize((size_t)(kPos * T)); err.resize((size_t)kPos);
        for (int p = 0; p < kHalf; p++) {
            for (int i = 0; i < T; i++) {
                const float a = (float)xr[i * kLanes + p], b = (float)xi[i * kLanes + p];
                w[p * T + i] = {a, -b}; w[(kPos - 1 - p) * T + (T - 1 - i)] = {a, b};
            }
            err[p] = err[kPos - 1 - p] = (float)std::max(0.0, e[p]);
        }
    }
};

} // namespace dect2::dvbt
