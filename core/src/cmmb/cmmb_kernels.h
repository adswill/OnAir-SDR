// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The vector kernels of the CMMB front end (cmmb_ofdm.cpp): the 4096 point transform of 5.7 on split arrays, a phase ramp, the filter
// between the pilots and the equaliser.
//
// The transform is radix 4, decimation in frequency, and leaves the bins where they come out: bin k is at place(k) of the output. The receiver
// picks the carriers out one by one anyway, so nothing is gained by putting them in order first.
#pragma once
#include "dect2/dsp/simd.h"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>
#if defined(__x86_64__)
#include <xmmintrin.h>
#elif defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace dect2::cmmb::kernel {

constexpr int kN = 4096;

// 4 x 4 values with rows and columns swapped; as, os: the distance from row to row
DECT2_SIMD_BODY void swap4(const float* a, size_t as, float* o, size_t os) {
#if defined(__x86_64__)
    __m128 r0 = _mm_loadu_ps(a), r1 = _mm_loadu_ps(a + as), r2 = _mm_loadu_ps(a + 2 * as), r3 = _mm_loadu_ps(a + 3 * as);
    _MM_TRANSPOSE4_PS(r0, r1, r2, r3);
    _mm_storeu_ps(o, r0); _mm_storeu_ps(o + os, r1); _mm_storeu_ps(o + 2 * os, r2); _mm_storeu_ps(o + 3 * os, r3);
#elif defined(__ARM_NEON)
    const float32x4x2_t p = vtrnq_f32(vld1q_f32(a), vld1q_f32(a + as)), q = vtrnq_f32(vld1q_f32(a + 2 * as), vld1q_f32(a + 3 * as));
    vst1q_f32(o, vcombine_f32(vget_low_f32(p.val[0]), vget_low_f32(q.val[0])));
    vst1q_f32(o + os, vcombine_f32(vget_low_f32(p.val[1]), vget_low_f32(q.val[1])));
    vst1q_f32(o + 2 * os, vcombine_f32(vget_high_f32(p.val[0]), vget_high_f32(q.val[0])));
    vst1q_f32(o + 3 * os, vcombine_f32(vget_high_f32(p.val[1]), vget_high_f32(q.val[1])));
#else
    for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) o[(size_t)c * os + (size_t)r] = a[(size_t)r * as + (size_t)c];
#endif
}

struct Tables {
    std::vector<float> w;                 // for each stage with the quarter length h = 1024, 256, 64, 16: h values of w^j, w^2j and w^3j, real and imaginary
    float w16[4][6];                      // the same for h = 4, by j
    std::vector<uint16_t> place;          // where bin k comes out
    Tables() : place((size_t)kN) {
        for (int h = 1024; h >= 16; h /= 4)
            for (int m = 1; m <= 3; m++)
                for (int part = 0; part < 2; part++)
                    for (int j = 0; j < h; j++) {
                        const double a = -2 * kPi * m * j / (4.0 * h);
                        w.push_back((float)(part ? std::sin(a) : std::cos(a)));
                    }
        for (int j = 0; j < 4; j++) for (int m = 1; m <= 3; m++) {
            const double a = -2 * kPi * m * j / 16;
            w16[j][2 * m - 2] = (float)std::cos(a); w16[j][2 * m - 1] = (float)std::sin(a);
        }
        for (int k = 0; k < kN; k++) {
            int p = 0;
            for (int d = 0, v = k; d < 6; d++, v >>= 2) p = 4 * p + (v & 3);
            // the last two stages leave eight groups of 16 side by side
            const int group = p / 16, sub = p % 16;
            place[(size_t)k] = (uint16_t)(group / 8 * 128 + sub * 8 + group % 8);
        }
    }
    static constexpr double kPi = 3.14159265358979323846;
};
inline const Tables& tables() { static const Tables t; return t; }

struct Quad { Vec8f ar, ai, br, bi, cr, ci, dr, di; };
DECT2_SIMD_BODY void butterfly(Quad& q) {   // without the twiddles
    const Vec8f t0r = q.ar + q.cr, t0i = q.ai + q.ci, t1r = q.ar - q.cr, t1i = q.ai - q.ci;
    const Vec8f t2r = q.br + q.dr, t2i = q.bi + q.di, t3r = q.bi - q.di, t3i = q.dr - q.br;
    q.ar = t0r + t2r; q.ai = t0i + t2i; q.br = t1r + t3r; q.bi = t1i + t3i;
    q.cr = t0r - t2r; q.ci = t0i - t2i; q.dr = t1r - t3r; q.di = t1i - t3i;
}

// In place; im and re swapped give the inverse (not scaled)
DECT2_SIMD_BODY void fftBody(float* re, float* im, const Tables& t) {
    const float* w = t.w.data();
    for (int h = 1024; h >= 16; h /= 4) {
        for (int at = 0; at < kN; at += 4 * h)
            for (int j = 0; j < h; j += 8) {
                float *r = re + at + j, *i = im + at + j;
                Quad q;
                DECT2_VEC_LOAD(q.ar, r); DECT2_VEC_LOAD(q.br, r + h); DECT2_VEC_LOAD(q.cr, r + 2 * h); DECT2_VEC_LOAD(q.dr, r + 3 * h);
                DECT2_VEC_LOAD(q.ai, i); DECT2_VEC_LOAD(q.bi, i + h); DECT2_VEC_LOAD(q.ci, i + 2 * h); DECT2_VEC_LOAD(q.di, i + 3 * h);
                butterfly(q);
                Vec8f c, s;
                DECT2_VEC_STORE(r, q.ar); DECT2_VEC_STORE(i, q.ai);
                DECT2_VEC_LOAD(c, w + j); DECT2_VEC_LOAD(s, w + h + j);
                const Vec8f yr = q.br * c - q.bi * s, yi = q.br * s + q.bi * c;
                DECT2_VEC_STORE(r + h, yr); DECT2_VEC_STORE(i + h, yi);
                DECT2_VEC_LOAD(c, w + 2 * h + j); DECT2_VEC_LOAD(s, w + 3 * h + j);
                const Vec8f zr = q.cr * c - q.ci * s, zi = q.cr * s + q.ci * c;
                DECT2_VEC_STORE(r + 2 * h, zr); DECT2_VEC_STORE(i + 2 * h, zi);
                DECT2_VEC_LOAD(c, w + 4 * h + j); DECT2_VEC_LOAD(s, w + 5 * h + j);
                const Vec8f ur = q.dr * c - q.di * s, ui = q.dr * s + q.di * c;
                DECT2_VEC_STORE(r + 3 * h, ur); DECT2_VEC_STORE(i + 3 * h, ui);
            }
        w += 6 * h;
    }
    // eight groups of 16 at once, one in each lane
    for (int at = 0; at < kN; at += 128) {
        alignas(32) float a[2][128];
        for (int p = 0; p < 2; p++) {
            const float* x = (p ? im : re) + at;
            for (int g = 0; g < 8; g += 4) for (int c = 0; c < 16; c += 4) swap4(x + g * 16 + c, 16, a[p] + c * 8 + g, 8);
        }
        Quad q[4];
        for (int j = 0; j < 4; j++) {
            Quad& u = q[j];
            const float *r = a[0] + 8 * j, *i = a[1] + 8 * j;
            DECT2_VEC_LOAD(u.ar, r); DECT2_VEC_LOAD(u.br, r + 32); DECT2_VEC_LOAD(u.cr, r + 64); DECT2_VEC_LOAD(u.dr, r + 96);
            DECT2_VEC_LOAD(u.ai, i); DECT2_VEC_LOAD(u.bi, i + 32); DECT2_VEC_LOAD(u.ci, i + 64); DECT2_VEC_LOAD(u.di, i + 96);
            butterfly(u);
            const float* c = t.w16[j];
            const Vec8f br = u.br * c[0] - u.bi * c[1], bi = u.br * c[1] + u.bi * c[0], cr = u.cr * c[2] - u.ci * c[3], ci = u.cr * c[3] + u.ci * c[2],
                        dr = u.dr * c[4] - u.di * c[5], di = u.dr * c[5] + u.di * c[4];
            u.br = br; u.bi = bi; u.cr = cr; u.ci = ci; u.dr = dr; u.di = di;
        }
        const auto last = [&](Quad v, int m) __attribute__((always_inline)) {
            butterfly(v);
            float *r = re + at + 32 * m, *i = im + at + 32 * m;
            DECT2_VEC_STORE(r, v.ar); DECT2_VEC_STORE(r + 8, v.br); DECT2_VEC_STORE(r + 16, v.cr); DECT2_VEC_STORE(r + 24, v.dr);
            DECT2_VEC_STORE(i, v.ai); DECT2_VEC_STORE(i + 8, v.bi); DECT2_VEC_STORE(i + 16, v.ci); DECT2_VEC_STORE(i + 24, v.di);
        };
        last({q[0].ar, q[0].ai, q[1].ar, q[1].ai, q[2].ar, q[2].ai, q[3].ar, q[3].ai}, 0);
        last({q[0].br, q[0].bi, q[1].br, q[1].bi, q[2].br, q[2].bi, q[3].br, q[3].bi}, 1);
        last({q[0].cr, q[0].ci, q[1].cr, q[1].ci, q[2].cr, q[2].ci, q[3].cr, q[3].ci}, 2);
        last({q[0].dr, q[0].di, q[1].dr, q[1].di, q[2].dr, q[2].di, q[3].dr, q[3].di}, 3);
    }
}
DECT2_AVX2_DISPATCH(inline void, fft, (float* re, float* im, const Tables& t), (re, im, t))

// y = x exp(j (a + step k)): 64 steps from a table, turned by the phase at the start of every 64
DECT2_SIMD_BODY void spinBody(const float* x, float* y, size_t n, double step, double a) {
    float tc[64], ts[64];
    for (int k = 0; k < 64; k++) { tc[k] = (float)std::cos(step * k); ts[k] = (float)std::sin(step * k); }
    const double c64 = std::cos(step * 64), s64 = std::sin(step * 64);
    double pc = std::cos(a), ps = std::sin(a);
    for (size_t k = 0; k < n; k += 64, x += 128, y += 128) {
        const float c0 = (float)pc, s0 = (float)ps;
        const size_t m = n - k < 64 ? n - k : 64;
        for (size_t i = 0; i < m; i++) {
            const float c = c0 * tc[i] - s0 * ts[i], s = c0 * ts[i] + s0 * tc[i], re = x[2 * i], im = x[2 * i + 1];
            y[2 * i] = re * c - im * s; y[2 * i + 1] = re * s + im * c;
        }
        const double p = pc * c64 - ps * s64; ps = pc * s64 + ps * c64; pc = p;
    }
}
DECT2_AVX2_DISPATCH(inline void, spin, (const float* x, float* y, size_t n, double step, double a), (x, y, n, step, a))

// |sum of x conj(w)|^2 over n complex values, n a multiple of 8
DECT2_SIMD_BODY float corrPowerBody(const float* x, const float* w, int n) {
    Vec8f same[2] = {}, cross[2] = {};   // xr wr and xi wi side by side; xr wi and xi wr
    for (int k = 0; k < 2 * n; k += 16)
        for (int h = 0; h < 2; h++) {
            Vec8f a, b;
            DECT2_VEC_LOAD(a, x + k + 8 * h); DECT2_VEC_LOAD(b, w + k + 8 * h);
            const Vec8f c = {b[1], b[0], b[3], b[2], b[5], b[4], b[7], b[6]};
            same[h] += a * b; cross[h] += a * c;
        }
    const Vec8f s = same[0] + same[1], c = cross[0] + cross[1];
    float re = 0, im = 0;
    for (int k = 0; k < 8; k += 2) { re += s[k] + s[k + 1]; im += c[k + 1] - c[k]; }
    return re * re + im * im;
}
DECT2_AVX2_DISPATCH(inline float, corrPower, (const float* x, const float* w, int n), (x, w, n))

// For `blocks` blocks of 64 complex values: the sum of conj(x[i]) x[i + lag] (lagSums) and the energy (energySums)
constexpr int kSumBlock = 64;
DECT2_SIMD_BODY void lagSumsBody(const float* x, size_t lag, size_t blocks, float* re, float* im) {
    for (size_t b = 0; b < blocks; b++, x += 2 * kSumBlock) {
        Vec8f same[2] = {}, cross[2] = {};
        for (int k = 0; k < 2 * kSumBlock; k += 16)
            for (int h = 0; h < 2; h++) {
                Vec8f u, v;
                DECT2_VEC_LOAD(u, x + k + 8 * h); DECT2_VEC_LOAD(v, x + 2 * lag + k + 8 * h);
                const Vec8f w = {v[1], v[0], v[3], v[2], v[5], v[4], v[7], v[6]};
                same[h] += u * v; cross[h] += u * w;
            }
        const Vec8f s = same[0] + same[1], c = cross[0] + cross[1];
        re[b] = ((s[0] + s[1]) + (s[2] + s[3])) + ((s[4] + s[5]) + (s[6] + s[7]));
        im[b] = ((c[0] - c[1]) + (c[2] - c[3])) + ((c[4] - c[5]) + (c[6] - c[7]));
    }
}
DECT2_AVX2_DISPATCH(inline void, lagSums, (const float* x, size_t lag, size_t blocks, float* re, float* im), (x, lag, blocks, re, im))
DECT2_SIMD_BODY void energySumsBody(const float* x, size_t blocks, float* e) {
    for (size_t b = 0; b < blocks; b++, x += 2 * kSumBlock) {
        Vec8f sum[2] = {};
        for (int k = 0; k < 2 * kSumBlock; k += 16)
            for (int h = 0; h < 2; h++) { Vec8f u; DECT2_VEC_LOAD(u, x + k + 8 * h); sum[h] += u * u; }
        const Vec8f s = sum[0] + sum[1];
        e[b] = ((s[0] + s[1]) + (s[2] + s[3])) + ((s[4] + s[5]) + (s[6] + s[7]));
    }
}
DECT2_AVX2_DISPATCH(inline void, energySums, (const float* x, size_t blocks, float* e), (x, blocks, e))

// For each of n carriers: 16 pilots from p[first] on (complex) times the 16 real weights of its pattern (each weight twice in a row in w)
DECT2_SIMD_BODY void filterBody(const float* p, const uint16_t* first, const uint16_t* pattern, const float* w, int n, float* o) {
    for (int i = 0; i < n; i++) {
        const float *a = p + 2 * (size_t)first[i], *b = w + 32 * (size_t)pattern[i];
        Vec8f sum = {};
        for (int k = 0; k < 32; k += 8) { Vec8f u, v; DECT2_VEC_LOAD(u, a + k); DECT2_VEC_LOAD(v, b + k); sum += u * v; }
        o[2 * i] = (sum[0] + sum[2]) + (sum[4] + sum[6]); o[2 * i + 1] = (sum[1] + sum[3]) + (sum[5] + sum[7]);
    }
}
DECT2_AVX2_DISPATCH(inline void, filter, (const float* p, const uint16_t* first, const uint16_t* pattern, const float* w, int n, float* o), (p, first, pattern, w, n, o))

// y += x g
DECT2_SIMD_BODY void addBody(const float* __restrict x, float g, int n, float* __restrict y) { for (int i = 0; i < n; i++) y[i] += x[i] * g; }
DECT2_AVX2_DISPATCH(inline void, add, (const float* x, float g, int n, float* y), (x, g, n, y))

// o = (a + b t) u v, u the turn of the symbol, v the turn of the carrier
DECT2_SIMD_BODY void channelBody(const float* __restrict a, const float* __restrict b, float t, const float* __restrict v, float ur, float ui, int n, float* __restrict o) {
    for (int i = 0; i < n; i++) {
        const float re = a[2 * i] + b[2 * i] * t, im = a[2 * i + 1] + b[2 * i + 1] * t;
        const float c = v[2 * i] * ur - v[2 * i + 1] * ui, s = v[2 * i] * ui + v[2 * i + 1] * ur;
        o[2 * i] = re * c - im * s; o[2 * i + 1] = re * s + im * c;
    }
}
DECT2_AVX2_DISPATCH(inline void, channel, (const float* a, const float* b, float t, const float* v, float ur, float ui, int n, float* o), (a, b, t, v, ur, ui, n, o))

// y = x / h, and how much the carrier is worth: the power of h over its noise (inv: one over it). Without a channel it is worth nothing.
DECT2_SIMD_BODY void equaliseBody(const float* __restrict x, const float* __restrict h, const float* __restrict inv, int n, float* __restrict y, float* __restrict worth) {
    for (int i = 0; i < n; i++) {
        const float hr = h[2 * i], hi = h[2 * i + 1], n2 = hr * hr + hi * hi, g = 1.f / (n2 + 1e-30f);
        y[2 * i] = (x[2 * i] * hr + x[2 * i + 1] * hi) * g; y[2 * i + 1] = (x[2 * i + 1] * hr - x[2 * i] * hi) * g;
        worth[i] = n2 > 1e-12f ? n2 * inv[i] : 0.f;
    }
}
DECT2_AVX2_DISPATCH(inline void, equalise, (const float* x, const float* h, const float* inv, int n, float* y, float* worth), (x, h, inv, n, y, worth))

} // namespace dect2::cmmb::kernel
