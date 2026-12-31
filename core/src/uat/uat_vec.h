// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner loops of the UAT burst receiver (uat_burst.cpp): low-pass, phase steps, correlation with the sync word at every sample, and the
// correlation of the received bits with every 5-bit waveform. Four values a vector on SSE2 and NEON, eight with AVX2.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace dect2 {
namespace uatvec {

typedef float Vec4f __attribute__((vector_size(16)));

#define UV_LOAD(p) ({ V v_; std::memcpy(&v_, (p), sizeof v_); v_; })   // no function: one that returns a vector warns about the ABI in g++
#define UV_STORE(p, v) std::memcpy((p), &(v), sizeof(v))

// A symmetric filter of 2 mid + 1 taps over complex samples in pairs: n floats out, reads n + 4 mid floats
template <class V> DECT2_SIMD_BODY void lowpassBody(const float* in, const float* taps, int mid, float* out, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    int i = 0;
    for (; i + 2 * L <= n; i += 2 * L) {
        V a = UV_LOAD(in + i + 2 * mid) * taps[mid], b = UV_LOAD(in + i + 2 * mid + L) * taps[mid];
        for (int k = 0; k < mid; k++) {
            const float *p = in + i + 2 * k, *q = in + i + 4 * mid - 2 * k;
            a += (UV_LOAD(p) + UV_LOAD(q)) * taps[k];
            b += (UV_LOAD(p + L) + UV_LOAD(q + L)) * taps[k];
        }
        UV_STORE(out + i, a); UV_STORE(out + i + L, b);
    }
    for (; i < n; i++) {
        float a = in[i + 2 * mid] * taps[mid];
        for (int k = 0; k < mid; k++) a += (in[i + 2 * k] + in[i + 4 * mid - 2 * k]) * taps[k];
        out[i] = a;
    }
}

constexpr int kChunk = 256;   // values worked out in one go, so that everything between stays in the first cache

// out[i] = the phase of complex sample i + 2 times the conjugate of sample i (fastAtan2 of fast_phase.h), i < n
template <class V> DECT2_SIMD_BODY void phaseStepsBody(const float* x, float* out, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    const V zero = {}, tiny = zero + 1e-37f, half = zero + 1.57079632679f, whole = zero + 3.14159265359f;
    float re[kChunk + 2], im[kChunk + 2], c[kChunk + 8] = {}, s[kChunk + 8] = {}, r[kChunk + 8];
    for (int o = 0; o < n; o += kChunk) {
        const int m = std::min(kChunk, n - o);
        const float* p = x + 2 * (size_t)o;
        for (int i = 0; i < m + 2; i++) { re[i] = p[2 * i]; im[i] = p[2 * i + 1]; }
        for (int i = 0; i < m; i++) { c[i] = re[i + 2] * re[i] + im[i + 2] * im[i]; s[i] = im[i + 2] * re[i] - re[i + 2] * im[i]; }
        for (int i = 0; i < m; i += L) {
            const V a = UV_LOAD(c + i), b = UV_LOAD(s + i);
            const V ax = a < zero ? -a : a, ay = b < zero ? -b : b;
            const V mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
            const V t = mn / (mx > tiny ? mx : tiny), u = t * t;
            V v = ((-0.0464964749f * u + 0.15931422f) * u - 0.327622764f) * u * t + t;
            v = ay > ax ? half - v : v;
            v = a < zero ? whole - v : v;
            v = b < zero ? -v : v;
            UV_STORE(r + i, v);
        }
        std::memcpy(out + o, r, (size_t)m * sizeof(float));
    }
}

// The 36 values b[i + 4 k] against the downlink sync word 0xEACDDA4E2, mean taken off, for i < n: num[i]^2 / (var[i] signVar) is the square of the
// normalised correlation. Reads n + 140 values. The word is taken two bits at a time (+ + is s, + - is d), and the sums over 36 values are built
// by doubling, so that nothing runs on from one position to the next.
template <class V> DECT2_SIMD_BODY void syncBody(const float* b, float meanSign, float* num, float* var, int n) {
    constexpr int L = sizeof(V) / sizeof(float), kRoom = kChunk + 152;
    float s[kRoom], d[kRoom], s4[kRoom], s8[kRoom], q[kRoom], q4[kRoom], q8[kRoom], outN[kChunk + 8], outV[kChunk + 8];
    float in[kRoom + 8];
    for (int o = 0; o < n; o += kChunk) {
        const int m = std::min(kChunk, n - o);
        std::memcpy(in, b + o, (size_t)(m + 140) * sizeof(float));
        std::memset(in + m + 140, 0, 16 * sizeof(float));
        for (int i = 0; i < m + 136; i += L) {
            const V u = UV_LOAD(in + i), v = UV_LOAD(in + i + 4), a = u + v, e = u - v, p = u * u + v * v;
            UV_STORE(s + i, a); UV_STORE(d + i, e); UV_STORE(q + i, p);
        }
        for (int i = 0; i < m + 128; i += L) { const V a = UV_LOAD(s + i) + UV_LOAD(s + i + 8), p = UV_LOAD(q + i) + UV_LOAD(q + i + 8); UV_STORE(s4 + i, a); UV_STORE(q4 + i, p); }
        for (int i = 0; i < m + 96; i += L) { const V a = UV_LOAD(s4 + i) + UV_LOAD(s4 + i + 16), p = UV_LOAD(q4 + i) + UV_LOAD(q4 + i + 16); UV_STORE(s8 + i, a); UV_STORE(q8 + i, p); }
        for (int i = 0; i < m; i += L) {
#define S(k) UV_LOAD(s + i + (k))
#define D(k) UV_LOAD(d + i + (k))
            const V dot = ((S(0) + D(8)) + (D(16) + D(24)) + (S(32) - S(40))) + ((S(48) - D(56)) + (S(64) - D(72)) + (D(80) + D(88)))
                        + ((S(112) - S(104)) + (D(120) - D(96)) + (D(136) - S(128)));
#undef S
#undef D
            const V sum = (UV_LOAD(s8 + i) + UV_LOAD(s8 + i + 32)) + (UV_LOAD(s8 + i + 64) + UV_LOAD(s8 + i + 96)) + UV_LOAD(s4 + i + 128);
            const V sq = (UV_LOAD(q8 + i) + UV_LOAD(q8 + i + 32)) + (UV_LOAD(q8 + i + 64) + UV_LOAD(q8 + i + 96)) + UV_LOAD(q4 + i + 128);
            const V a = dot - meanSign * sum, v = sq - sum * sum * (1.f / 36);
            UV_STORE(outN + i, a); UV_STORE(outV + i, v);
        }
        std::memcpy(num + o, outN, (size_t)m * sizeof(float));
        std::memcpy(var + o, outV, (size_t)m * sizeof(float));
    }
}

// The first i in [i, n) with num[i]^2 >= k var[i] and var[i] > least, or n
template <class V> DECT2_SIMD_BODY int nextPeakBody(const float* num, const float* var, float k, float least, int i, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    const V zero = {}, one = zero + 1.f, low = zero + least;
    for (; i + 16 <= n; i += 16) {
        V any = zero;
        for (int j = 0; j < 16; j += L) {
            const V a = UV_LOAD(num + i + j), v = UV_LOAD(var + i + j);
            V hit = a * a >= k * v ? one : zero;
            hit = v > low ? hit : zero;
            any += hit;
        }
        float t[L], sum = 0;
        UV_STORE(t, any);
        for (float v : t) sum += v;
        if (sum > 0) break;
    }
    for (; i < n; i++) if (num[i] * num[i] >= k * var[i] && var[i] > least) return i;
    return n;
}

// The correlation of the bits with a 0 and with a 1: y[b][0], y[b][1] are its real and imaginary parts for a b. ref[b][m]: the conjugate of sample m
// of the waveform of b, carrier taken off; turn: the carrier's phase, turned by dTurn a bit.
DECT2_SIMD_BODY void bitCorrelate(const cf32* x, const cf32 (*ref)[4], cf32 turn, cf32 dTurn, float* const (*y)[2], int n) {
    float tr = turn.real(), ti = turn.imag();
    const float dr = dTurn.real(), di = dTurn.imag();
    for (int k = 0; k < n; k++, x += 4) {
        for (int b = 0; b < 2; b++) {
            float re = 0, im = 0;
            for (int m = 0; m < 4; m++) {
                re += x[m].real() * ref[b][m].real() - x[m].imag() * ref[b][m].imag();
                im += x[m].real() * ref[b][m].imag() + x[m].imag() * ref[b][m].real();
            }
            y[b][0][k] = re * tr - im * ti; y[b][1][k] = re * ti + im * tr;
        }
        const float r = tr * dr - ti * di, i = tr * di + ti * dr, g = 1.5f - 0.5f * (r * r + i * i);   // g: back to length 1
        tr = r * g; ti = i * g;
    }
}

// The strongest of the sixteen 5-bit waveforms around bit k + 2 with a 0 there (best0) and with a 1 (best1), as a power; k < n. (cs, sn)[4 + q]: the turn
// in front of a bit that q more zeros than ones went before. Reads n + 4 bits rounded up, writes n rounded up to eight.
template <class V> DECT2_SIMD_BODY void fiveBitsBody(const float* const (*y)[2], const float* cs, const float* sn, float* best0, float* best1, int n) {
    constexpr int L = sizeof(V) / sizeof(float);
    for (int k = 0; k < n; k += L) {
        V ar[32], ai[32];
        for (int b = 0; b < 2; b++) { ar[b] = UV_LOAD(y[b][0] + k); ai[b] = UV_LOAD(y[b][1] + k); }
        for (int j = 1; j < 5; j++) {
            V tr[2][5], ti[2][5];   // the bit after `ones` ones and j - ones zeros
            for (int b = 0; b < 2; b++) {
                const V r = UV_LOAD(y[b][0] + k + j), i = UV_LOAD(y[b][1] + k + j);
                for (int ones = 0; ones <= j; ones++) {
                    const float c = cs[4 + j - 2 * ones], s = sn[4 + j - 2 * ones];
                    tr[b][ones] = r * c - i * s; ti[b][ones] = r * s + i * c;
                }
            }
            for (int p = (1 << j) - 1; p >= 0; p--) {
                const int ones = (p & 1) + (p >> 1 & 1) + (p >> 2 & 1) + (p >> 3 & 1);
                const V r = ar[p], i = ai[p];
                ar[2 * p + 1] = r + tr[1][ones]; ai[2 * p + 1] = i + ti[1][ones];
                ar[2 * p] = r + tr[0][ones]; ai[2 * p] = i + ti[0][ones];
            }
        }
        V best[2] = {};
        for (int p = 0; p < 32; p++) {
            const V e = ar[p] * ar[p] + ai[p] * ai[p];
            V& t = best[(p >> 2) & 1];   // the middle bit of the five
            t = e > t ? e : t;
        }
        UV_STORE(best0 + k, best[0]); UV_STORE(best1 + k, best[1]);
    }
}

#ifdef DECT2_X86_DISPATCH
#define UV_DISPATCH(ret, name, params, args) \
    DECT2_AVX2_TARGET inline ret name##Avx2 params { return name##Body<Vec8f> args; } \
    inline ret name params { if (cpuHasAvx2()) return name##Avx2 args; return name##Body<Vec4f> args; }
#else
#define UV_DISPATCH(ret, name, params, args) inline ret name params { return name##Body<Vec4f> args; }
#endif
UV_DISPATCH(void, lowpass, (const float* in, const float* taps, int mid, float* out, int n), (in, taps, mid, out, n))
UV_DISPATCH(void, phaseSteps, (const float* x, float* out, int n), (x, out, n))
UV_DISPATCH(void, sync, (const float* b, float meanSign, float* num, float* var, int n), (b, meanSign, num, var, n))
UV_DISPATCH(int, nextPeak, (const float* num, const float* var, float k, float least, int i, int n), (num, var, k, least, i, n))
UV_DISPATCH(void, fiveBits, (const float* const (*y)[2], const float* cs, const float* sn, float* best0, float* best1, int n), (y, cs, sn, best0, best1, n))
#undef UV_DISPATCH
#undef UV_LOAD
#undef UV_STORE

} // namespace uatvec
} // namespace dect2
