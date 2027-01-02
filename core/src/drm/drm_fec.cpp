// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM channel coding: CRC, energy dispersal, interleavers, constellations, multilevel coding with the punctured convolutional code.
#include "dect2/drm/drm_fec.h"
#include "drm_internal.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include "dect2/common/crc.h"
#include <map>
#include <mutex>
#include "dect2/common/mathconst.h"

namespace dect2 { namespace drm {

// ---------------------------------------------------------------- CRC (Annex D)

uint32_t crc8(const uint8_t* bits, size_t n) { return crc::bits(bits, n, 8, 0x1D, 0xFF, 0xFF); }        // all ones at the start, 1's complement before transmission
uint32_t crc16(const uint8_t* bits, size_t n) { return crc::bits(bits, n, 16, 0x1021, 0xFFFF, 0xFFFF); }
uint32_t crc8Bytes(const uint8_t* bytes, size_t n) { return crc::generic(bytes, n, 8, 0x1D, 0xFF, false, false, 0xFF); }
uint32_t crc16Bytes(const uint8_t* bytes, size_t n) { return crc::crc16Genibus(bytes, n); }

// ---------------------------------------------------------------- energy dispersal (clause 7.2.2): P(X) = X^9 + X^5 + 1, all ones at the start

void prbs(uint8_t* out, size_t n) {
    uint32_t r = 0x1FF;                                     // bit i = stage i; stage 0 is the newest
    for (size_t i = 0; i < n; i++) {
        const uint32_t o = ((r >> 8) ^ (r >> 4)) & 1u;
        out[i] = (uint8_t)o;
        r = ((r << 1) | o) & 0x1FF;
    }
}

// ---------------------------------------------------------------- interleaver permutation (clauses 7.3.3.0, 7.6)

const std::vector<int>& interleavePerm(int xin, int t) {
    static std::mutex mu;
    static std::map<std::pair<int, int>, std::vector<int>> cache;
    std::lock_guard<std::mutex> lk(mu);
    auto it = cache.find({xin, t});
    if (it != cache.end()) return it->second;
    std::vector<int> pi((size_t)std::max(xin, 1), 0);
    int s = 1;
    while (s < xin) s <<= 1;
    const int q = s / 4 - 1;
    for (int i = 1; i < xin; i++) {
        long v = ((long)t * pi[(size_t)i - 1] + q) % s;
        while (v >= xin) v = ((long)t * v + q) % s;
        pi[(size_t)i] = (int)v;
    }
    return cache.emplace(std::make_pair(xin, t), std::move(pi)).first->second;
}

// ---------------------------------------------------------------- constellations (clause 7.4, figures 26, 29, 30)

float qamNorm(int levels) { return levels == 1 ? dect2::math::k1OverSqrt2f : levels == 2 ? 0.31622777f : 0.15430335f; }

int railValue(int levels, int b0, int b1, int b2) {
    const int idx = b0 + 2 * b1 + 4 * b2;                   // the figures give 7 - 2 idx (64-QAM), 3 - 2 idx (16-QAM), 1 - 2 idx (4-QAM)
    return ((1 << levels) - 1) - 2 * idx;
}

cf32 qamMap(int levels, const uint8_t* b) {
    const float a = qamNorm(levels);
    const int re = railValue(levels, b[0], levels > 1 ? b[1] : 0, levels > 2 ? b[2] : 0);
    const int im = railValue(levels, b[levels], levels > 1 ? b[levels + 1] : 0, levels > 2 ? b[levels + 2] : 0);
    return cf32(a * (float)re, a * (float)im);
}

void qamDemapHard(int levels, cf32 z, uint8_t* bits) {
    const float a = qamNorm(levels);
    const float rails[2] = {z.real() / a, z.imag() / a};
    const int n = 1 << levels;
    for (int r = 0; r < 2; r++) {
        int best = 0; float bd = 1e30f;
        for (int idx = 0; idx < n; idx++) {
            const float d = std::fabs(rails[r] - (float)((n - 1) - 2 * idx));
            if (d < bd) { bd = d; best = idx; }
        }
        for (int l = 0; l < levels; l++) bits[r * levels + l] = (uint8_t)((best >> l) & 1);
    }
}

// ---------------------------------------------------------------- convolutional code

namespace {
uint32_t genMask(int octal) {                               // tap t of the register <-> bit (6 - t) of the polynomial
    uint32_t m = 0;
    for (int t = 0; t < 7; t++) if ((octal >> (6 - t)) & 1) m |= 1u << t;
    return m;
}
const uint32_t kGen[3] = {genMask(0133), genMask(0171), genMask(0145)};   // outputs 3, 4, 5 repeat 0, 1, 2

inline int parity(uint32_t v) { return __builtin_parity(v); }

// A butterfly goes from the states j and j + 32 to 2 j and 2 j + 1. Every polynomial has its first and its last tap set, so its four branches are
// one value with two signs: these are the signs of s0, s1 and s2 for j -> 2 j (the one from j + 32, and the one to 2 j + 1, have the other sign).
struct Trellis {
    alignas(32) float sg[3][32];
    uint8_t br[64][2];       // for next state ns and predecessor choice b: index 0..7 of the three output bits (o0 | o1 << 1 | o2 << 2)
    Trellis() {
        for (int ns = 0; ns < 64; ns++)
            for (int b = 0; b < 2; b++) {
                const int s = (ns >> 1) | (b << 5), u = ns & 1;
                const uint32_t w = (uint32_t)u | ((uint32_t)s << 1);
                br[ns][b] = (uint8_t)(parity(w & kGen[0]) | (parity(w & kGen[1]) << 1) | (parity(w & kGen[2]) << 2));
            }
        for (int j = 0; j < 32; j++) for (int o = 0; o < 3; o++) sg[o][j] = parity(((uint32_t)j << 1) & kGen[o]) ? -1.f : 1.f;
    }
};
const Trellis& trellis() { static const Trellis t; return t; }

typedef int32_t Vec8i __attribute__((vector_size(32)));
typedef int8_t Vec8b __attribute__((vector_size(8)));

DECT2_SIMD_BODY Vec8f pick(const Vec8i& up, const Vec8f& a, const Vec8f& b) {   // up: a, else b
    Vec8i x, y; std::memcpy(&x, &a, sizeof x); std::memcpy(&y, &b, sizeof y);
    x = (x & up) | (y & ~up);
    Vec8f r; std::memcpy(&r, &x, sizeof r);
    return r;
}

// dec: 32 bytes a step; byte j has bit 0 for the state 2 j and bit 1 for 2 j + 1 (1: it came from j + 32)
DECT2_SIMD_BODY void forwardPassBody(const Trellis& T, const float* soft, int steps, int8_t* dec) {
    float pm[64];
    for (int i = 0; i < 64; i++) pm[i] = -1e30f;
    pm[0] = 0;
    for (int i = 0; i < steps; i++, dec += 32) {
        const float* sf = soft + (size_t)i * 6;
        const float s0 = sf[0] + sf[3], s1 = sf[1] + sf[4], s2 = sf[2] + sf[5];
        Vec8f e[4], o[4], best;
        for (int g = 0; g < 4; g++) {
            Vec8f lo, hi, g0, g1, g2;
            DECT2_VEC_LOAD(lo, pm + 8 * g); DECT2_VEC_LOAD(hi, pm + 32 + 8 * g);
            DECT2_VEC_LOAD(g0, T.sg[0] + 8 * g); DECT2_VEC_LOAD(g1, T.sg[1] + 8 * g); DECT2_VEC_LOAD(g2, T.sg[2] + 8 * g);
            const Vec8f p0 = g0 * s0, p1 = g1 * s1, p2 = g2 * s2, x = p0 + p1 + p2;
            const Vec8f c0 = lo + x, c1 = hi - x, c2 = lo - x, c3 = hi + x;
            const Vec8i m0 = c1 > c0, m1 = c3 > c2;   // the upper branch wins only when it is greater
            e[g] = pick(m0, c1, c0); o[g] = pick(m1, c3, c2);
            const Vec8b d = __builtin_convertvector((m0 & 1) | (m1 & 2), Vec8b);
            std::memcpy(dec + 8 * g, &d, 8);
            const Vec8i w = e[g] > o[g];
            const Vec8f top = pick(w, e[g], o[g]);
            if (g == 0) best = top;
            else { const Vec8i v = top > best; best = pick(v, top, best); }
        }
        float top = best[0];
        for (int l = 1; l < 8; l++) top = std::max(top, best[l]);
        for (int g = 0; g < 4; g++) {   // keeps the metrics near zero
            const Vec8f a = e[g] - top, b = o[g] - top;
#if defined(__clang__) || __GNUC__ >= 12
            const Vec8f z0 = __builtin_shufflevector(a, b, 0, 8, 1, 9, 2, 10, 3, 11), z1 = __builtin_shufflevector(a, b, 4, 12, 5, 13, 6, 14, 7, 15);
            DECT2_VEC_STORE(pm + 16 * g, z0); DECT2_VEC_STORE(pm + 16 * g + 8, z1);
#else
            for (int l = 0; l < 8; l++) { pm[16 * g + 2 * l] = a[l]; pm[16 * g + 2 * l + 1] = b[l]; }
#endif
        }
    }
}
DECT2_AVX2_DISPATCH(static void, forwardPass, (const Trellis& T, const float* soft, int steps, int8_t* dec), (T, soft, steps, dec))
}

void convEncode(const uint8_t* in, int n, uint8_t* out) {
    uint32_t s = 0;
    for (int i = 0; i < n + 6; i++) {
        const uint32_t u = i < n ? (in[i] & 1u) : 0u;
        const uint32_t w = u | (s << 1);
        for (int j = 0; j < 6; j++) out[(size_t)i * 6 + (size_t)j] = (uint8_t)parity(w & kGen[j % 3]);
        s = ((s << 1) | u) & 63u;
    }
}

void viterbiDecode(const float* soft, int n, uint8_t* out) {
    const int steps = n + 6;
    static thread_local std::vector<int8_t> dec;
    dec.resize((size_t)steps * 32);
    forwardPass(trellis(), soft, steps, dec.data());
    uint32_t st = 0;
    for (int i = steps - 1; i >= 0; i--) {
        if (i < n) out[i] = (uint8_t)(st & 1u);
        const uint32_t b = ((uint32_t)dec[(size_t)i * 32 + (st >> 1)] >> (st & 1u)) & 1u;
        st = (st >> 1) | (b << 5);
    }
}

// ---------------------------------------------------------------- multilevel coding

int mlcBitsA(int n1, int rx, int ry) { return n1 > 0 ? (2 * n1 * rx) / ry : 0; }
int mlcBitsB(int n2, int rx, int ry) { return rx * ((2 * n2 - 12) / ry); }

namespace {
const PunctPattern* findPattern(int rx, int ry) {
    for (const auto& p : kPunct) if (p.rx == rx && p.ry == ry) return &p;
    return nullptr;
}
int bitIntlT(int levels, int level) {                       // clause 7.3.3.0: multiplier of the bit interleaver, 0 = this level is not interleaved
    if (levels == 3) return level == 0 ? 0 : level == 1 ? 13 : 21;
    if (levels == 2) return level == 0 ? 13 : 21;
    return 21;
}
}

struct MlcCode::Impl {
    int levels = 1, nCells = 0, n1 = 0, n2 = 0;
    int m1[3] = {}, m2[3] = {};                 // information bits per level and part
    int steps[3] = {};                          // encoder steps per level (information + 6 tail)
    std::vector<uint32_t> map[3];               // transmitted position -> index into the mother code output
    const std::vector<int>* permA[3] = {};      // bit interleaver of each level and part (nullptr: none)
    const std::vector<int>* permB[3] = {};
};

MlcCode::MlcCode(const MlcParams& p) : p_(p), d_(std::make_shared<Impl>()) {
    Impl& d = *d_;
    d.levels = p.levels; d.n1 = p.n1; d.n2 = p.n2; d.nCells = p.n1 + p.n2;
    for (int l = 0; l < p.levels; l++) {
        const PunctPattern* pa = p.n1 > 0 ? findPattern(p.rxA[l], p.ryA[l]) : nullptr;
        const PunctPattern* pb = findPattern(p.rxB[l], p.ryB[l]);
        assert(pb && (p.n1 == 0 || pa));
        if (p.fac) {
            d.m1[l] = 0;
            d.m2[l] = (2 * p.n2 * p.rxB[l]) / p.ryB[l] - 6;
        } else {
            d.m1[l] = mlcBitsA(p.n1, p.rxA[l], p.ryA[l]);
            d.m2[l] = mlcBitsB(p.n2, p.rxB[l], p.ryB[l]);
        }
        const int M = d.m1[l] + d.m2[l];
        d.steps[l] = M + 6;
        std::vector<uint32_t>& mp = d.map[l];
        mp.clear();
        for (int i = 0; i < d.m1[l]; i++) {
            const int c = i % pa->cols;
            for (int j = 0; j < 6; j++) if (pa->row[j][c]) mp.push_back((uint32_t)(i * 6 + j));
        }
        for (int i = d.m1[l]; i < M; i++) {
            const int c = (i - d.m1[l]) % pb->cols;
            for (int j = 0; j < 6; j++) if (pb->row[j][c]) mp.push_back((uint32_t)(i * 6 + j));
        }
        if (p.fac) {                                           // the FAC punctures the tail with the data pattern
            for (int i = M; i < M + 6; i++) {
                const int c = (i - d.m1[l]) % pb->cols;
                for (int j = 0; j < 6; j++) if (pb->row[j][c]) mp.push_back((uint32_t)(i * 6 + j));
            }
        } else {                                               // Table 28
            const int r = (2 * p.n2 - 12) - p.ryB[l] * ((2 * p.n2 - 12) / p.ryB[l]);
            for (int t = 0; t < 6; t++)
                for (int j = 0; j < 6; j++) if (kTailPunct[r][j][t]) mp.push_back((uint32_t)((M + t) * 6 + j));
        }
        assert((int)mp.size() == 2 * d.nCells);
        const int t = bitIntlT(p.levels, l);
        d.permA[l] = (t && p.n1 > 0) ? &interleavePerm(2 * p.n1, t) : nullptr;
        d.permB[l] = t ? &interleavePerm(2 * p.n2, t) : nullptr;
        l1_ += d.m1[l]; l2_ += d.m2[l];
    }
}

void MlcCode::encode(const uint8_t* u, cf32* cells) const {
    const Impl& d = *d_;
    const int N = d.nCells;
    std::vector<uint8_t> y[3];
    std::vector<uint8_t> x, c, v((size_t)2 * N);
    const uint8_t* a = u;                                      // part A bits: levels in order
    const uint8_t* b = u + l1_;                                // part B bits
    for (int l = 0; l < d.levels; l++) {
        x.assign(a, a + d.m1[l]); a += d.m1[l];
        x.insert(x.end(), b, b + d.m2[l]); b += d.m2[l];
        c.assign((size_t)d.steps[l] * 6, 0);
        convEncode(x.data(), (int)x.size(), c.data());
        for (int i = 0; i < 2 * N; i++) v[(size_t)i] = c[d.map[l][(size_t)i]];
        y[l].assign((size_t)2 * N, 0);
        for (int i = 0; i < 2 * d.n1; i++) y[l][(size_t)i] = d.permA[l] ? v[(size_t)(*d.permA[l])[(size_t)i]] : v[(size_t)i];
        for (int i = 0; i < 2 * d.n2; i++) y[l][(size_t)(2 * d.n1 + i)] = d.permB[l] ? v[(size_t)(2 * d.n1 + (*d.permB[l])[(size_t)i])] : v[(size_t)(2 * d.n1 + i)];
    }
    uint8_t bits[6];
    for (int i = 0; i < N; i++) {
        for (int l = 0; l < d.levels; l++) { bits[l] = y[l][(size_t)(2 * i)]; bits[d.levels + l] = y[l][(size_t)(2 * i + 1)]; }
        cells[i] = qamMap(d.levels, bits);
    }
}

// decisions between the levels; true when two sweeps in a row gave the same bits and the cells agree with them
static bool hardDecode(const MlcCode::Impl& d, int l1_, const cf32* z, const float* w, uint8_t* u, int iterations) {
    const int N = d.nCells, L = d.levels, nPts = 1 << L;
    const float a = qamNorm(L), a2 = a * a;
    std::vector<uint8_t> yHard[3];
    bool known[3] = {false, false, false};
    std::vector<float> llr((size_t)2 * N), v((size_t)2 * N);
    std::vector<uint8_t> xs[3], prev[3];
    bool settled = L == 1; float doubt = 0;
    std::vector<float> soft;
    std::vector<uint8_t> c, hv((size_t)2 * N);
    for (int it = 0; it < std::max(1, iterations); it++) {
        for (int l = 0; l < L; l++) {
            // soft values of the bits of level l, given the decisions that are known
            uint32_t kmask = 0;
            for (int q = 0; q < L; q++) if (q != l && known[q] && (it > 0 || q < l)) kmask |= 1u << q;
            for (int i = 0; i < N; i++) {
                const float rail[2] = {z[i].real() / a, z[i].imag() / a};
                for (int r = 0; r < 2; r++) {
                    uint32_t kv = 0;
                    for (int q = 0; q < L; q++) if (kmask & (1u << q)) kv |= (uint32_t)yHard[q][(size_t)(2 * i + r)] << q;
                    float d0 = 1e30f, d1 = 1e30f;
                    for (int idx = 0; idx < nPts; idx++) {
                        if ((((uint32_t)idx ^ kv) & kmask) != 0) continue;
                        const float e = rail[r] - (float)((nPts - 1) - 2 * idx);
                        const float dd = e * e;
                        if ((idx >> l) & 1) d1 = std::min(d1, dd); else d0 = std::min(d0, dd);
                    }
                    llr[(size_t)(2 * i + r)] = w[i] * a2 * (d1 - d0);
                }
            }
            // deinterleave and depuncture
            for (int i = 0; i < 2 * d.n1; i++) v[(size_t)(d.permA[l] ? (*d.permA[l])[(size_t)i] : i)] = llr[(size_t)i];
            for (int i = 0; i < 2 * d.n2; i++) v[(size_t)(2 * d.n1 + (d.permB[l] ? (*d.permB[l])[(size_t)i] : i))] = llr[(size_t)(2 * d.n1 + i)];
            soft.assign((size_t)d.steps[l] * 6, 0.f);
            for (int i = 0; i < 2 * N; i++) soft[d.map[l][(size_t)i]] = v[(size_t)i];
            xs[l].assign((size_t)(d.m1[l] + d.m2[l]), 0);
            viterbiDecode(soft.data(), d.m1[l] + d.m2[l], xs[l].data());
            // re-encode: the hard decisions of this level in the transmitted (interleaved) order
            c.assign((size_t)d.steps[l] * 6, 0);
            convEncode(xs[l].data(), (int)xs[l].size(), c.data());
            for (int i = 0; i < 2 * N; i++) hv[(size_t)i] = c[d.map[l][(size_t)i]];
            yHard[l].assign((size_t)2 * N, 0);
            for (int i = 0; i < 2 * d.n1; i++) yHard[l][(size_t)i] = d.permA[l] ? hv[(size_t)(*d.permA[l])[(size_t)i]] : hv[(size_t)i];
            for (int i = 0; i < 2 * d.n2; i++) yHard[l][(size_t)(2 * d.n1 + i)] = d.permB[l] ? hv[(size_t)(2 * d.n1 + (*d.permB[l])[(size_t)i])] : hv[(size_t)(2 * d.n1 + i)];
            if (l == 1) {   // the part of the soft weight that the decoded bits contradict: more than usual, and the decisions may have settled on wrong bits
                float no = 0, all = 1e-30f;
                for (int i = 0; i < 2 * N; i++) { const float q = soft[d.map[l][(size_t)i]]; all += std::fabs(q); if ((q < 0) != (hv[(size_t)i] != 0)) no += std::fabs(q); }
                doubt = no / all;
            }
            known[l] = true;
        }
        if (it >= 1) { settled = true; for (int l = 0; l < L; l++) settled = settled && xs[l] == prev[l]; }
        if (settled && it >= 2) break;
        for (int l = 0; l < L; l++) prev[l] = xs[l];
    }
    uint8_t* pa = u;
    uint8_t* pb = u + l1_;
    for (int l = 0; l < L; l++) {
        std::memcpy(pa, xs[l].data(), (size_t)d.m1[l]); pa += d.m1[l];
        std::memcpy(pb, xs[l].data() + d.m1[l], (size_t)d.m2[l]); pb += d.m2[l];
    }
    return settled && doubt < 0.0016f;   // measured: of the wrong bits after such a decoding 1 in 100 or fewer were left below this
}

static inline float maxStar(float a, float b) { const float m = a > b ? a : b, d = a > b ? a - b : b - a; const float x = d < 3.f ? 3.f - d : 0.f; return m + 0.0485f * x + 0.0605f * x * x; }   // ln(1 + e^-d) within 0.05
// BCJR over the mother code: in = LLR (ln P0/P1) of the 6 outputs of every step, out = a posteriori LLR of the same outputs, bits = decisions
static void bcjr(const float* in, int n, uint8_t* bits, float* app) {
    const Trellis& T = trellis(); const int steps = n + 6;
    static thread_local std::vector<float> al; al.resize((size_t)(steps + 1) * 64);
    const auto ms = maxStar;
    std::vector<float> bms((size_t)steps * 8);
    for (int i = 0; i < steps; i++) { const float* f = in + i * 6; const float s0 = 0.5f * (f[0] + f[3]), s1 = 0.5f * (f[1] + f[4]), s2 = 0.5f * (f[2] + f[5]); for (int o = 0; o < 8; o++) bms[(size_t)(i * 8 + o)] = ((o & 1) ? -s0 : s0) + ((o & 2) ? -s1 : s1) + ((o & 4) ? -s2 : s2); }
    for (int k = 0; k < 64; k++) al[(size_t)k] = k ? -1e9f : 0.f;
    for (int i = 0; i < steps; i++) {
        const float *a = &al[(size_t)i * 64], *bm = &bms[(size_t)i * 8]; float* b = &al[(size_t)(i + 1) * 64]; float top = -1e30f;
        for (int ns = 0; ns < 64; ns++) { if (i >= n && (ns & 1)) { b[ns] = -1e9f; continue; } b[ns] = ms(a[ns >> 1] + bm[T.br[ns][0]], a[(ns >> 1) | 32] + bm[T.br[ns][1]]); top = std::max(top, b[ns]); }
        for (int ns = 0; ns < 64; ns++) b[ns] -= top;
    }
    float be[64], bn[64]; for (int k = 0; k < 64; k++) be[k] = k ? -1e9f : 0.f;
    for (int i = steps - 1; i >= 0; i--) {
        const float *a = &al[(size_t)i * 64], *bm = &bms[(size_t)i * 8]; float o[8]; for (float& v : o) v = -1e9f; float u0 = -1e9f, u1 = -1e9f; for (int k = 0; k < 64; k++) bn[k] = -1e9f;
        for (int ns = 0; ns < 64; ns++) { if (be[ns] < -1e8f) continue; for (int c = 0; c < 2; c++) { const int s = (ns >> 1) | (c << 5), x = T.br[ns][c]; const float g = be[ns] + bm[x], m = a[s] + g; o[x] = ms(o[x], m); bn[s] = ms(bn[s], g); if (ns & 1) u1 = std::max(u1, m); else u0 = std::max(u0, m); } }
        if (i < n) bits[i] = u1 > u0;
        float L[3]; for (int q = 0; q < 3; q++) { float p0 = -1e9f, p1 = -1e9f; for (int x = 0; x < 8; x++) { if ((x >> q) & 1) p1 = ms(p1, o[x]); else p0 = ms(p0, o[x]); } L[q] = p0 - p1; }
        for (int q = 0; q < 6; q++) app[i * 6 + q] = L[q % 3];
        float top = -1e30f; for (float v : bn) top = std::max(top, v); for (int k = 0; k < 64; k++) be[k] = bn[k] - top;
    }
}
void MlcCode::decode(const cf32* z, const float* w, uint8_t* u, int iterations) const {
    const Impl& d = *d_; const int N = d.nCells, L = d.levels, nPts = 1 << L; const float a = qamNorm(L), a2 = a * a;
    if (hardDecode(d, l1_, z, w, u, L == 1 ? 1 : std::max(3, iterations))) return;
    // The exact soft values need weights that are 1 / noise. The decisions tell whether they are: the weighted distance of the cells to the nearest
    // point is below 1 then, the one to the decided points above.
    auto away = [&](const std::vector<cf32>& c) { double e = 0; for (int i = 0; i < N; i++) e += (double)w[i] * std::norm(z[i] - c[(size_t)i]); return e / N + 1e-12; };
    std::vector<cf32> pts((size_t)N);
    encode(u, pts.data());
    const double decided = away(pts);
    for (int i = 0; i < N; i++) { uint8_t b[6]; qamDemapHard(L, z[i], b); pts[(size_t)i] = qamMap(L, b); }
    const double nearest = away(pts);
    const float scale = (float)(decided < 1 ? 1 / decided : nearest > 1 ? 1 / nearest : 1.0);
    const int IT = std::min(4, std::max(iterations, 1));
    std::vector<float> pri[3], llr((size_t)2 * N), v((size_t)2 * N), soft, app; std::vector<uint8_t> xs[3]; for (auto& p : pri) p.assign((size_t)2 * N, 0.f);
    std::vector<uint8_t> prevX[3]; bool same = false;
    for (int it = 0; it < IT && !same; it++) { same = it > 0; for (int l = 0; l < L; l++) {
        for (int i = 0; i < N; i++) for (int r = 0; r < 2; r++) {
            const float x = (r ? z[i].imag() : z[i].real()) / a; float m0 = -1e9f, m1 = -1e9f;
            for (int idx = 0; idx < nPts; idx++) { const float e = x - (float)((nPts - 1) - 2 * idx); float m = -scale * w[i] * a2 * e * e; for (int q = 0; q < L; q++) if (q != l) { const float p = 0.5f * pri[q][(size_t)(2 * i + r)]; m += ((idx >> q) & 1) ? -p : p; } if ((idx >> l) & 1) m1 = maxStar(m1, m); else m0 = maxStar(m0, m); }
            llr[(size_t)(2 * i + r)] = std::max(-40.f, std::min(40.f, m0 - m1));
        }
        for (int i = 0; i < 2 * d.n1; i++) v[(size_t)(d.permA[l] ? (*d.permA[l])[(size_t)i] : i)] = llr[(size_t)i];
        for (int i = 0; i < 2 * d.n2; i++) v[(size_t)(2 * d.n1 + (d.permB[l] ? (*d.permB[l])[(size_t)i] : i))] = llr[(size_t)(2 * d.n1 + i)];
        soft.assign((size_t)d.steps[l] * 6, 0.f); app.assign(soft.size(), 0.f);
        for (int i = 0; i < 2 * N; i++) soft[d.map[l][(size_t)i]] = v[(size_t)i];
        const int nb = d.m1[l] + d.m2[l]; xs[l].assign((size_t)nb, 0); bcjr(soft.data(), nb, xs[l].data(), app.data());
        if (prevX[l] != xs[l]) { same = false; prevX[l] = xs[l]; }
        for (int i = 0; i < 2 * N; i++) { const size_t m = d.map[l][(size_t)i]; v[(size_t)i] = std::max(-30.f, std::min(30.f, app[m] - soft[m])); }   // extrinsic
        for (int i = 0; i < 2 * d.n1; i++) pri[l][(size_t)i] = v[(size_t)(d.permA[l] ? (*d.permA[l])[(size_t)i] : i)];
        for (int i = 0; i < 2 * d.n2; i++) pri[l][(size_t)(2 * d.n1 + i)] = v[(size_t)(2 * d.n1 + (d.permB[l] ? (*d.permB[l])[(size_t)i] : i))];
    } }
    std::vector<uint8_t> us((size_t)infoBits());
    uint8_t* pa = us.data(); uint8_t* pb = pa + l1_;
    for (int l = 0; l < L; l++) { std::memcpy(pa, xs[l].data(), (size_t)d.m1[l]); pa += d.m1[l]; std::memcpy(pb, xs[l].data() + d.m1[l], (size_t)d.m2[l]); pb += d.m2[l]; }
    encode(us.data(), pts.data());
    if (away(pts) < decided) std::memcpy(u, us.data(), us.size());   // the codeword nearer to what was received
}

}} // namespace dect2::drm
