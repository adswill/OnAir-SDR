// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// All Bluetooth channels of a capture at once, 4 Msps each: one low-pass filter shared by channels a fixed distance (2 MHz) apart. For every output the
// products of the filter's taps and the input are folded over the period after which every channel's oscillator is back where it was (8 samples at 16 Msps),
// and a small Fourier sum over the folded values gives each channel. What comes out is what a mixer and the same filter per channel give, for any input rate:
// where the oscillators have no common period within the filter, nothing is folded and only the oscillators' symmetry is used.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace dect2::auracast {

struct ChannelBank {
    static constexpr int kMaxOut = 264;       // outputs of a call, rounded up to a multiple of 8
    int L = 0, M = 0, G = 0, rows = 0;        // taps; the period the products are folded over; vectors of 8 in it; periods in the filter
    int U = 0, nMax = 0, mid = 0, count = 0;  // pairs of folded values; channels -nMax .. nMax around the middle one, which has number mid of count
    int zero = 0;
    std::vector<float> h;                     // the taps in rows of 8 G
    std::vector<int> up, dn;                  // where the folded values u samples after and before the filter's middle are (dn -1: the two are the same one)
    std::vector<float> cs, sn;                // [n][u]
    std::vector<float> rc, rs;                // [n][i]: the oscillator of channel n at entry i (whole steps: the output's number, else the input sample's in the block)
    bool whole = false;
    int turns = 0;
    std::vector<float> fr, fi, tr, ti;        // work: the folded values of eight outputs, their sums and differences in pairs

    // taps: symmetric, odd in number. spacing: between channels, in turns per sample. step: input samples per output when whole, else 0. block: input samples of a call
    void configure(const std::vector<float>& taps, double spacing, int channels, int step, int block) {
        using dect2::math::kPi;
        L = (int)taps.size(); count = channels; mid = channels / 2; nMax = std::max(mid, channels - 1 - mid);
        // the period with the least arithmetic: a multiple of the oscillators' common one, or none (the whole filter)
        M = L;
        auto cost = [&](int m) { return 2.0 * ((L + m - 1) / m) * ((m + 7) / 8) + 0.25 * (nMax + 1) * m + 0.5 * m; };
        for (int q = 1; q < L; q++) {
            const double t = q * spacing, err = std::fabs(t - std::round(t));
            if (err * nMax * L / q < 1e-4 && cost(q) < cost(M)) M = q;
        }
        G = (M + 7) / 8; rows = (L + M - 1) / M;
        h.assign((size_t)(rows * G * 8), 0.f);
        for (int t = 0; t < L; t++) h[(size_t)(t / M * G * 8 + t % M)] = taps[(size_t)t];
        const int c = L / 2;
        zero = c % M; U = M / 2;
        up.assign((size_t)U, 0); dn = up;
        for (int u = 1; u <= U; u++) { up[(size_t)u - 1] = (c + u) % M; dn[(size_t)u - 1] = 2 * u == M ? -1 : (c - u % M + M) % M; }
        cs.assign((size_t)((nMax + 1) * std::max(U, 1)), 0.f); sn = cs;
        whole = step > 0;
        turns = whole ? kMaxOut : block + 1;
        rc.assign((size_t)((nMax + 1) * turns), 0.f); rs = rc;
        for (int n = 0; n <= nMax; n++) {
            for (int u = 1; u <= U; u++) { const double a = 2 * kPi * n * spacing * u; cs[(size_t)(n * U + u - 1)] = (float)std::cos(a); sn[(size_t)(n * U + u - 1)] = (float)std::sin(a); }
            for (int i = 0; i < turns; i++) { const double a = 2 * kPi * std::remainder(n * spacing * i * (step ? step : 1), 1.0); rc[(size_t)(n * turns + i)] = (float)std::cos(a); rs[(size_t)(n * turns + i)] = (float)-std::sin(a); }
        }
        fr.assign((size_t)(8 * G * 8), 0.f); fi = fr;
        tr.assign((size_t)(16 * std::max(U, 1)), 0.f); ti = tr;
    }
};

// no outputs of every channel; output k is filtered from the L samples at a + at[k], b + at[k] on (and reads up to M + 8 beyond them), its oscillators are at
// entry idx[k]. yr[i], yi[i]: where channel i goes (up to 7 more than no are written), null for a channel that is not wanted.
DECT2_SIMD_BODY void bankRunBody(ChannelBank& B, const float* a, const float* b, const int* at, const int* idx, int no, float* const* yr, float* const* yi) {
    const int S = B.G * 8, U = B.U;
    float* const fr = B.fr.data(); float* const fi = B.fi.data();
    float* const sr = B.tr.data(); float* const si = B.ti.data();
    for (int k = 0; k < no; k += 8) {
        for (int q = 0; q < 8; q += 4) {                                  // four outputs at a time: one alone would wait for its own sums
            const float* xa[4]; const float* xb[4];
            for (int e = 0; e < 4; e++) { const int o = at[std::min(k + q + e, no - 1)]; xa[e] = a + o; xb[e] = b + o; }
            for (int g = 0; g < S; g += 8) {
                Vec8f a0 = {}, a1 = {}, a2 = {}, a3 = {}, b0 = {}, b1 = {}, b2 = {}, b3 = {}, c, u;
                const float* h = B.h.data() + g;
                for (int j = 0, o = g; j < B.rows; j++, h += S, o += B.M) {
                    DECT2_VEC_LOAD(c, h);
                    DECT2_VEC_LOAD(u, xa[0] + o); a0 += c * u; DECT2_VEC_LOAD(u, xb[0] + o); b0 += c * u;
                    DECT2_VEC_LOAD(u, xa[1] + o); a1 += c * u; DECT2_VEC_LOAD(u, xb[1] + o); b1 += c * u;
                    DECT2_VEC_LOAD(u, xa[2] + o); a2 += c * u; DECT2_VEC_LOAD(u, xb[2] + o); b2 += c * u;
                    DECT2_VEC_LOAD(u, xa[3] + o); a3 += c * u; DECT2_VEC_LOAD(u, xb[3] + o); b3 += c * u;
                }
                float* x = fr + q * S + g; float* y = fi + q * S + g;
                DECT2_VEC_STORE(x, a0); DECT2_VEC_STORE(x + S, a1); DECT2_VEC_STORE(x + 2 * S, a2); DECT2_VEC_STORE(x + 3 * S, a3);
                DECT2_VEC_STORE(y, b0); DECT2_VEC_STORE(y + S, b1); DECT2_VEC_STORE(y + 2 * S, b2); DECT2_VEC_STORE(y + 3 * S, b3);
            }
        }
        // one folded value of the eight outputs (put together in a register: eight single stores and a vector load would wait for each other)
#define DECT2_BANK_COL(f, m) Vec8f{(f)[m], (f)[S + (m)], (f)[2 * S + (m)], (f)[3 * S + (m)], (f)[4 * S + (m)], (f)[5 * S + (m)], (f)[6 * S + (m)], (f)[7 * S + (m)]}
        const Vec8f r0 = DECT2_BANK_COL(fr, B.zero), i0 = DECT2_BANK_COL(fi, B.zero);
        for (int u = 0; u < U; u++) {
            const int p = B.up[(size_t)u], m = B.dn[(size_t)u];
            const Vec8f x = DECT2_BANK_COL(fr, p), z = DECT2_BANK_COL(fi, p);
            Vec8f y = {}, w = {};
            if (m >= 0) { y = DECT2_BANK_COL(fr, m); w = DECT2_BANK_COL(fi, m); }
            const Vec8f s0 = x + y, d0 = m >= 0 ? x - y : y, s1 = z + w, d1 = m >= 0 ? z - w : w;
            float* s = sr + 16 * u; float* t = si + 16 * u;
            DECT2_VEC_STORE(s, s0); DECT2_VEC_STORE(s + 8, d0); DECT2_VEC_STORE(t, s1); DECT2_VEC_STORE(t + 8, d1);
        }
#undef DECT2_BANK_COL
        Vec8f v;
        if (yr[B.mid]) {
            Vec8f r = r0, i = i0;
            for (int u = 0; u < U; u++) { DECT2_VEC_LOAD(v, sr + 16 * u); r += v; DECT2_VEC_LOAD(v, si + 16 * u); i += v; }
            DECT2_VEC_STORE(yr[B.mid] + k, r); DECT2_VEC_STORE(yi[B.mid] + k, i);
        }
        for (int n = 1; n <= B.nMax; n++) {
            const bool above = B.mid + n < B.count && yr[B.mid + n], below = n <= B.mid && yr[B.mid - n];
            if (!above && !below) continue;
            Vec8f cr = r0, ci = i0, dr = {}, di = {};
            const float* c = B.cs.data() + n * U; const float* s = B.sn.data() + n * U;
            for (int u = 0; u < U; u++) {
                DECT2_VEC_LOAD(v, sr + 16 * u); cr += v * c[u];
                DECT2_VEC_LOAD(v, si + 16 * u); ci += v * c[u];
                DECT2_VEC_LOAD(v, sr + 8 + 16 * u); dr += v * s[u];
                DECT2_VEC_LOAD(v, si + 8 + 16 * u); di += v * s[u];
            }
            const float* rc = B.rc.data() + n * B.turns; const float* rs = B.rs.data() + n * B.turns;
            Vec8f tc, ts;
            if (B.whole) { DECT2_VEC_LOAD(tc, rc + k); DECT2_VEC_LOAD(ts, rs + k); }   // whole steps: idx[k] is k
            else {
                int o[8];
                for (int q = 0; q < 8; q++) o[q] = idx[std::min(k + q, no - 1)];
                tc = Vec8f{rc[o[0]], rc[o[1]], rc[o[2]], rc[o[3]], rc[o[4]], rc[o[5]], rc[o[6]], rc[o[7]]};
                ts = Vec8f{rs[o[0]], rs[o[1]], rs[o[2]], rs[o[3]], rs[o[4]], rs[o[5]], rs[o[6]], rs[o[7]]};
            }
            const Vec8f pr = cr + di, pi = ci - dr, mr = cr - di, mi = ci + dr;
            const Vec8f ur = pr * tc - pi * ts, ui = pr * ts + pi * tc, lr = mr * tc + mi * ts, li = mi * tc - mr * ts;
            if (above) { DECT2_VEC_STORE(yr[B.mid + n] + k, ur); DECT2_VEC_STORE(yi[B.mid + n] + k, ui); }
            if (below) { DECT2_VEC_STORE(yr[B.mid - n] + k, lr); DECT2_VEC_STORE(yi[B.mid - n] + k, li); }
        }
    }
}
DECT2_AVX2_DISPATCH(inline void, bankRun, (ChannelBank& B, const float* a, const float* b, const int* at, const int* idx, int no, float* const* yr, float* const* yi), (B, a, b, at, idx, no, yr, yi))

// The sum of the powers of n samples (a multiple of 8), none counted for more than most: a click is no signal
DECT2_SIMD_BODY float clippedPowerBody(const float* a, const float* b, float most, int n) {
    const Vec8f m = Vec8f{} + most;
    Vec8f s = {}, u, v;
    for (int k = 0; k < n; k += 8) { DECT2_VEC_LOAD(u, a + k); DECT2_VEC_LOAD(v, b + k); u = u * u + v * v; s += u < m ? u : m; }
    return s[0] + s[1] + s[2] + s[3] + s[4] + s[5] + s[6] + s[7];
}
DECT2_AVX2_DISPATCH(inline float, clippedPower, (const float* a, const float* b, float most, int n), (a, b, most, n))

} // namespace dect2::auracast
