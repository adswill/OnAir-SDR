// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/dsp/ldpc.h"
#include "dect2/fec/fec_proto.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/minsum_corr.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#if defined(DECT2_X86_DISPATCH)
#include <immintrin.h>
#endif
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
#include <arm_neon.h>
#include <cstdint>
#include <vector>
#endif

namespace dect2 {

#if !(defined(__ARM_NEON) && !defined(DECT2_NO_SIMD))
namespace {
// Branch-free min-sum kernels over one connection (Z checks at a time); the compiler vectorises them (AVX2 clone on x86-64).
DECT2_SIMD_BODY void minSumAccumulateBody(const float* __restrict Lj, float* __restrict min1, float* __restrict min2,
                                         int* __restrict idx1, uint32_t* __restrict sg, int j, int Z) {
    for (int m = 0; m < Z; m++) {
        const float x = Lj[m], a = std::fabs(x);
        uint32_t sb; std::memcpy(&sb, &x, 4);
        sg[m] ^= sb & 0x80000000u;
        const float m1 = min1[m], m2 = min2[m];
        const bool lt = a < m1;
        min2[m] = lt ? m1 : (a < m2 ? a : m2);
        idx1[m] = lt ? j : idx1[m];
        min1[m] = lt ? a : m1;
    }
}
DECT2_SIMD_BODY void minSumApplyBody(float* __restrict Lj, float* __restrict mj, const float* __restrict min1, const float* __restrict min2,
                                    const int* __restrict idx1, const uint32_t* __restrict sg, int j, int Z, float alpha) {
    for (int m = 0; m < Z; m++) {
        const float mag = (idx1[m] == j ? min2[m] : min1[m]) * alpha;
        uint32_t sb; std::memcpy(&sb, &Lj[m], 4);
        uint32_t mb; std::memcpy(&mb, &mag, 4);
        mb |= (sg[m] ^ (sb & 0x80000000u));
        float nm; std::memcpy(&nm, &mb, 4);
        const float old = mj[m];
        mj[m] = nm;
        Lj[m] = nm - old;
    }
}
} // namespace
#endif

namespace {
// The two-minimum correction (dect2/dsp/minsum_corr.h) with `boxCorr`: min1 is replaced in place (it never grows)
DECT2_SIMD_BODY void boxCorrectMin1(float* __restrict min1, const float* __restrict min2, int Z) {
    for (int m = 0; m < Z; m++) min1[m] = boxMin1(min1[m], min2[m]);
}
} // namespace

LdpcCode::LdpcCode(int k, int n, const std::vector<std::vector<int>>& rows) : k_(k), n_(n), m_(n - k) {
    // the parity-check tables: core/src/fec/fec_proto.cpp (C++) or the Rust crate onair_fec
    fecp::LdpcTables t;
    if (!fecp::ldpcBuild(k, n, rows, t)) {   // an unusable code (n <= k, fewer than 360 parity bits, a negative address) stays empty
        k_ = n_ = m_ = 0;
        chkStart_.assign(1, 0);
        return;
    }
    q_ = t.q;
    groups_ = (int)rows.size();
    layers_.assign(t.q, {});
    for (int l = 0; l < t.q; l++) for (int e = t.layerStart[l]; e < t.layerStart[l + 1]; e++) layers_[l].push_back({t.layerGroup[e], t.layerShift[e]});
    chkStart_ = std::move(t.chkStart);
    chkVar_ = std::move(t.chkVar);
    encP_ = std::move(t.encP);
    encD_ = std::move(t.encD);
}

void LdpcCode::encode(std::vector<uint8_t>& bits) const {
    bits.resize(n_);
    std::fill(bits.begin() + k_, bits.end(), 0);
    for (size_t e = 0; e < encP_.size(); e++) bits[k_ + encP_[e]] ^= bits[encD_[e]];
    for (int j = 1; j < m_; j++) bits[k_ + j] ^= bits[k_ + j - 1];
}

bool LdpcCode::decodeBp(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters) const {
    const int E = chkStart_[m_];
    std::vector<float> R(E, 0.f), L(llr.begin(), llr.end()), q;
    hard.assign(n_, 0);
    int it = 0;
    bool ok = false;
    for (; it < maxIter; it++) {
        for (int j = 0; j < m_; j++) {
            const int s = chkStart_[j], t = chkStart_[j + 1];
            q.resize((size_t)(t - s));
            // tanh rule with the product of all others obtained from the total product (zeros handled apart)
            float prod = 1.f; int zeros = 0, zi = -1;
            for (int e = s; e < t; e++) {
                const float v = L[(size_t)chkVar_[e]] - R[(size_t)e];
                q[(size_t)(e - s)] = v;
                const float th = std::tanh(0.5f * std::max(-30.f, std::min(30.f, v)));
                if (std::fabs(th) < 1e-7f) { zeros++; zi = e; continue; }
                prod *= th;
            }
            for (int e = s; e < t; e++) {
                const float v = q[(size_t)(e - s)];
                float other;
                if (zeros > 1) other = 0;
                else if (zeros == 1) other = e == zi ? prod : 0;
                else other = prod / std::tanh(0.5f * std::max(-30.f, std::min(30.f, v)));
                other = std::max(-0.9999999f, std::min(0.9999999f, other));
                const float r = 2.f * std::atanh(other);
                R[(size_t)e] = r;
                L[(size_t)chkVar_[e]] = v + r;
            }
        }
        for (int i = 0; i < n_; i++) hard[(size_t)i] = L[(size_t)i] < 0;
        ok = true;
        for (int j = 0; j < m_ && ok; j++) {
            int p = 0;
            for (int e = chkStart_[j]; e < chkStart_[j + 1]; e++) p ^= hard[(size_t)chkVar_[e]];
            if (p) ok = false;
        }
        if (ok) { it++; break; }
    }
    if (iters) *iters = it;
    return ok;
}

bool LdpcCode::decode(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters) const {
    const int E = chkStart_[m_];
    std::vector<float> c2v(E, 0.f), v2c(E, 0.f), total(n_);
    hard.assign(n_, 0);
    const float alpha = 0.8f; // normalisation factor
    int it = 0;
    bool ok = false;
    for (; it < maxIter; it++) {
        // variable -> check: total LLR minus the check's own contribution
        std::copy(llr.begin(), llr.end(), total.begin());
        for (int e = 0; e < E; e++) total[chkVar_[e]] += c2v[e];
        for (int e = 0; e < E; e++) v2c[e] = total[chkVar_[e]] - c2v[e];
        // check update (min-sum)
        for (int j = 0; j < m_; j++) {
            int s = chkStart_[j], t = chkStart_[j + 1];
            float min1 = 1e30f, min2 = 1e30f;
            int idx1 = -1;
            int sign = 0;
            for (int e = s; e < t; e++) {
                float a = std::fabs(v2c[e]);
                if (v2c[e] < 0) sign ^= 1;
                if (a < min1) { min2 = min1; min1 = a; idx1 = e; }
                else if (a < min2) min2 = a;
            }
            for (int e = s; e < t; e++) {
                float mag = (e == idx1 ? min2 : min1) * alpha;
                int sg = sign ^ (v2c[e] < 0 ? 1 : 0);
                c2v[e] = sg ? -mag : mag;
            }
        }
        // decisions and syndrome
        std::copy(llr.begin(), llr.end(), total.begin());
        for (int e = 0; e < E; e++) total[chkVar_[e]] += c2v[e];
        for (int i = 0; i < n_; i++) hard[i] = total[i] < 0;
        ok = true;
        for (int j = 0; j < m_ && ok; j++) {
            int p = 0;
            for (int e = chkStart_[j]; e < chkStart_[j + 1]; e++) p ^= hard[chkVar_[e]];
            if (p) ok = false;
        }
        if (ok) { it++; break; }
    }
    if (iters) *iters = it;
    return ok;
}

DECT2_SIMD_MEMBER_BODY bool LdpcCode::decodeFastBody(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, bool boxCorr) const {
    constexpr int Z = 360;
    constexpr float kBig = 1e4f;
    const int q = q_, G = groups_;
    // posterior LLRs: information groups [G][Z]; parity groups [q][Z+1] with a leading pad slot (index -1)
    std::vector<float> inf((size_t)G * Z), par((size_t)q * (Z + 1));
    auto P = [&](int r) { return par.data() + (size_t)r * (Z + 1) + 1; };
    for (int i = 0; i < G * Z; i++) inf[i] = llr[i];
    for (int r = 0; r < q; r++) {
        float* p = P(r);
        p[-1] = kBig;
        for (int m = 0; m < Z; m++) p[m] = llr[k_ + r + q * m];
    }
    // check-to-variable messages per layer and connection (+2 parity connections)
    std::vector<size_t> base(q + 1, 0);
    for (int r = 0; r < q; r++) base[r + 1] = base[r] + (layers_[r].size() + 2) * Z;
    std::vector<float> msg(base[q], 0.f);
    std::vector<float> L, min1(Z), min2(Z);
    std::vector<int> idx1(Z);
    std::vector<uint32_t> sg(Z);
    int it = 0;
    bool ok = false;
    for (; it < maxIter; it++) {
        for (int r = 0; r < q; r++) {
            const auto& cn = layers_[r];
            const int nc = (int)cn.size() + 2;
            L.assign((size_t)nc * Z, 0.f);
            float* mr = msg.data() + base[r];
            // gather variable-to-check messages
            for (int j = 0; j < nc; j++) {
                float* Lj = L.data() + (size_t)j * Z;
                const float* mj = mr + (size_t)j * Z;
                if (j < (int)cn.size()) {
                    const float* src = inf.data() + (size_t)cn[j].group * Z;
                    const int s = cn[j].shift;
                    // check m reads variable n = (m - s) mod Z
                    for (int m = s; m < Z; m++) Lj[m] = src[m - s] - mj[m];
                    for (int m = 0; m < s; m++) Lj[m] = src[m - s + Z] - mj[m];
                } else {
                    const float* src = (j == (int)cn.size()) ? P(r) : (r > 0 ? P(r - 1) : P(q - 1) - 1);
                    for (int m = 0; m < Z; m++) Lj[m] = src[m] - mj[m];
                }
            }
            // min-sum over the nc connections, for all 360 checks of the layer at once
            for (int m = 0; m < Z; m++) { min1[m] = 1e30f; min2[m] = 1e30f; idx1[m] = -1; sg[m] = 0; }
            for (int j = 0; j < nc; j++) {
                const float* Lj = L.data() + (size_t)j * Z;
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
                const int32x4_t jv = vdupq_n_s32(j);
                for (int m = 0; m < Z; m += 4) {
                    float32x4_t x = vld1q_f32(Lj + m);
                    float32x4_t a = vabsq_f32(x);
                    float32x4_t m1 = vld1q_f32(&min1[m]), m2 = vld1q_f32(&min2[m]);
                    uint32x4_t lt = vcltq_f32(a, m1);
                    vst1q_f32(&min2[m], vbslq_f32(lt, m1, vminq_f32(m2, a)));
                    vst1q_s32(&idx1[m], vbslq_s32(lt, jv, vld1q_s32(&idx1[m])));
                    vst1q_f32(&min1[m], vminq_f32(m1, a));
                    vst1q_u32(&sg[m], veorq_u32(vld1q_u32(&sg[m]), vandq_u32(vreinterpretq_u32_f32(x), vdupq_n_u32(0x80000000u))));
                }
#else
                minSumAccumulateBody(Lj, min1.data(), min2.data(), idx1.data(), sg.data(), j, Z);
#endif
            }
            if (boxCorr) boxCorrectMin1(min1.data(), min2.data(), Z);
            for (int j = 0; j < nc; j++) {
                float* Lj = L.data() + (size_t)j * Z;
                float* mj = mr + (size_t)j * Z;
#if defined(__ARM_NEON) && !defined(DECT2_NO_SIMD)
                const int32x4_t jv = vdupq_n_s32(j);
                const float32x4_t al = vdupq_n_f32(alpha);
                for (int m = 0; m < Z; m += 4) {
                    float32x4_t x = vld1q_f32(Lj + m);
                    uint32x4_t isMin = vceqq_s32(vld1q_s32(&idx1[m]), jv);
                    float32x4_t mag = vmulq_f32(vbslq_f32(isMin, vld1q_f32(&min2[m]), vld1q_f32(&min1[m])), al);
                    uint32x4_t sbit = veorq_u32(vld1q_u32(&sg[m]), vandq_u32(vreinterpretq_u32_f32(x), vdupq_n_u32(0x80000000u)));
                    float32x4_t nm = vreinterpretq_f32_u32(vorrq_u32(vreinterpretq_u32_f32(mag), sbit));
                    float32x4_t old = vld1q_f32(mj + m);
                    vst1q_f32(mj + m, nm);
                    vst1q_f32(Lj + m, vsubq_f32(nm, old)); // posterior increment (a variable can appear twice in a layer)
                }
#else
                minSumApplyBody(Lj, mj, min1.data(), min2.data(), idx1.data(), sg.data(), j, Z, alpha);
#endif
                if (j < (int)cn.size()) {
                    float* dst = inf.data() + (size_t)cn[j].group * Z;
                    const int s = cn[j].shift;
                    for (int m = s; m < Z; m++) dst[m - s] += Lj[m];
                    for (int m = 0; m < s; m++) dst[m - s + Z] += Lj[m];
                } else {
                    float* dst = (j == (int)cn.size()) ? P(r) : (r > 0 ? P(r - 1) : P(q - 1) - 1);
                    for (int m = 0; m < Z; m++) dst[m] += Lj[m];
                }
            }
            P(q - 1)[-1] = kBig; // the non-existent parity bit before the first one stays known
        }
        // syndrome check on hard decisions
        ok = true;
        for (int r = 0; r < q && ok; r++) {
            const auto& cn = layers_[r];
            for (int m = 0; m < Z; m++) {
                int p = (P(r)[m] < 0) ^ (r > 0 ? (P(r - 1)[m] < 0) : (m > 0 ? (P(q - 1)[m - 1] < 0) : 0));
                for (const auto& c : cn) {
                    int n = m - c.shift; if (n < 0) n += Z;
                    p ^= inf[(size_t)c.group * Z + n] < 0;
                }
                if (p) { ok = false; break; }
            }
        }
        if (ok) { it++; break; }
    }
    hard.assign(n_, 0);
    for (int i = 0; i < G * Z; i++) hard[i] = inf[i] < 0;
    for (int r = 0; r < q; r++) for (int m = 0; m < Z; m++) hard[k_ + r + q * m] = P(r)[m] < 0;
    if (iters) *iters = it;
    return ok;
}

#if defined(DECT2_X86_DISPATCH)
DECT2_AVX2_TARGET bool LdpcCode::decodeFastAvx2(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, bool boxCorr) const {
    return decodeFastBody(llr, maxIter, hard, iters, alpha, boxCorr);
}
#endif

bool LdpcCode::decodeFast(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, bool boxCorr) const {
#if defined(DECT2_X86_DISPATCH)
    if (cpuHasAvx2()) return decodeFastAvx2(llr, maxIter, hard, iters, alpha, boxCorr);
#endif
    return decodeFastBody(llr, maxIter, hard, iters, alpha, boxCorr);
}

// ---- the same layered decoder on 8-bit values
// Ranges keep every stored value inside int8: posteriors are clamped to +-96, messages are +-31, so "posterior - old message" is at most 127; the
// sum "posterior + (new - old message)" is made in int and clamped.

namespace {
constexpr int kQMax = 96, kQMsg = 31;

// The 360 checks of a layer are worked on as 384 lanes: a whole number of vectors of any width, so no loop has a scalar rest. The last 24 lanes hold
// whatever the neighbouring memory holds; they never reach a real lane.
constexpr int kZ = 360, kLanes = 384;

// kVec lanes as one value: 32 on x86 (one AVX2 register, two of SSE), 16 elsewhere: GCC keeps a value of two NEON registers in memory. Written out because the compilers' own vectoriser wants proof that the five or six
// arrays of these loops do not overlap, and takes the scalar path when it cannot have it.
#if defined(__x86_64__) || defined(__i386__)
constexpr int kVec = 32;
typedef int8_t Q8 __attribute__((vector_size(32)));
#else
constexpr int kVec = 16;
typedef int8_t Q8 __attribute__((vector_size(16)));
#endif
DECT2_SIMD_BODY void q8Load(Q8& v, const int8_t* p) { std::memcpy(&v, p, sizeof v); }
DECT2_SIMD_BODY void q8Store(int8_t* p, const Q8& v) { std::memcpy(p, &v, sizeof v); }

// The values that reach the 360 checks of a layer: nc edges, src[j] the posteriors of edge j in the order of the checks, less the old messages. Keeps
// them in L and finds the two smallest magnitudes, the edge of the smallest and the product of the signs.
DECT2_SIMD_BODY void q8Input(const int8_t* const* src, const int8_t* msg, int8_t* L, int nc, int8_t* min1, int8_t* min2, int8_t* idx1, int8_t* sg) {
    for (int m = 0; m < kLanes; m += kVec) {
        Q8 m1 = Q8{} + (int8_t)127, m2 = m1, ix = Q8{} - (int8_t)1, s = Q8{};
        for (int j = 0; j < nc; j++) {
            const size_t at = (size_t)j * kLanes + (size_t)m;
            Q8 x, o;
            q8Load(x, src[j] + m); q8Load(o, msg + at);
            x -= o;
            const Q8 n = x < 0, a = (x ^ n) - n;
            const Q8 lt = a < m1, l2 = a < m2;
            m2 = (a & l2) | (m2 & ~l2);
            m2 = (m1 & lt) | (m2 & ~lt);
            m1 = (a & lt) | (m1 & ~lt);
            ix = ((Q8{} + (int8_t)j) & lt) | (ix & ~lt);
            s ^= x;                       // only the sign bit is used
            q8Store(L + at, x);
        }
        q8Store(min1 + m, m1); q8Store(min2 + m, m2); q8Store(idx1 + m, ix); q8Store(sg + m, s);
    }
}
// The normalisation (alpha in steps of 1/32) and the limit of a message, on the two minima of a check instead of on every one of its messages
DECT2_SIMD_BODY void q8Scale(int8_t* v, int k32) {
    int8_t t[kLanes];
    for (int m = 0; m < kLanes; m++) {
        const uint16_t w = (uint16_t)(((uint16_t)(uint8_t)v[m] * (uint16_t)k32 + 16) >> 5);
        t[m] = (int8_t)(w > kQMsg ? kQMsg : w);
    }
    std::memcpy(v, t, kLanes);
}
// new message, and the posterior moved by the change of the message (held in +-kQMax: the limits are taken before the sum, which then fits 8 bits)
DECT2_SIMD_BODY void q8Output(const int8_t* Lj, int8_t* mj, int8_t* dst, const int8_t* s1, const int8_t* s2, const int8_t* idx1, const int8_t* sg, int8_t j) {
    const Q8 vj = (Q8{} + j), top = (Q8{} + (int8_t)kQMax);
    for (int m = 0; m < kLanes; m += kVec) {
        Q8 x, o, d, m1, m2, ix, s;
        q8Load(x, Lj + m); q8Load(o, mj + m); q8Load(d, dst + m); q8Load(m1, s1 + m); q8Load(m2, s2 + m); q8Load(ix, idx1 + m); q8Load(s, sg + m);
        const Q8 eq = ix == vj, neg = (s ^ x) < 0;
        const Q8 nm = (((m2 & eq) | (m1 & ~eq)) ^ neg) - neg;
        const Q8 inc = nm - o, up = inc > 0;
        const Q8 hi = top - (inc & up), lo = -top - (inc & ~up);
        const Q8 gh = d > hi; d = (hi & gh) | (d & ~gh);
        const Q8 gl = d < lo; d = (lo & gl) | (d & ~gl);
        q8Store(mj + m, nm);
        q8Store(dst + m, d + inc);
    }
}
// The two-minimum correction: min1 + g(min1 + min2) - g(min2 - min1), not below 0. g falls in steps of one from g(0) = steps; thr[k]: the first
// argument where it is k or less, so g(t) is the number of thresholds above t (but for a constant, which cancels).
DECT2_SIMD_BODY void q8BoxCorr(int8_t* __restrict min1, const int8_t* __restrict min2, const uint8_t* thr, int steps) {
    constexpr int kChunk = 64;
    for (int b = 0; b < kLanes; b += kChunk) {
        uint8_t sum[kChunk], dif[kChunk]; int8_t c[kChunk];
        for (int m = 0; m < kChunk; m++) {
            sum[m] = (uint8_t)(min1[b + m] + min2[b + m]);
            dif[m] = (uint8_t)(min2[b + m] - min1[b + m]);
            c[m] = 0;
        }
        for (int k = 0; k < steps; k++) {
            const uint8_t t = thr[k];
            for (int m = 0; m < kChunk; m++) c[m] = (int8_t)(c[m] + (int8_t)(sum[m] < t ? 1 : 0) - (int8_t)(dif[m] < t ? 1 : 0));
        }
        for (int m = 0; m < kChunk; m++) {                // min1 <= 127 and c in -steps..0
            const int8_t v = (int8_t)(min1[b + m] + c[m]);
            min1[b + m] = v > 0 ? v : (int8_t)0;
        }
    }
}
DECT2_SIMD_BODY void q8XorLanes(int8_t* dst, const int8_t* src) {
    for (int m = 0; m < kLanes; m += kVec) { Q8 a, b; q8Load(a, dst + m); q8Load(b, src + m); q8Store(dst + m, a ^ b); }
}
DECT2_SIMD_BODY int q8Negative(const int8_t* v) {
    int n = 0;
    for (int m = 0; m < kZ; m++) n += v[m] < 0;
    return n;
}
// round to nearest, limited to +-kQMsg: the limits first, so that the conversion is one instruction on every processor
DECT2_SIMD_BODY void q8Quantise(const float* __restrict in, int8_t* __restrict out, int n, float scale) {
    for (int i = 0; i < n; i++) {
        float t = in[i] * scale;
        t = t > (float)kQMsg ? (float)kQMsg : t;
        t = t < (float)-kQMsg ? (float)-kQMsg : t;
        const float r = (t + 12582912.f) - 12582912.f;    // 1.5 * 2^23: rounds half to even, as nearbyint
        out[i] = (int8_t)(int32_t)r;
    }
}
// How the correction falls: thr[k], k < return value, see q8BoxCorr. The part of g that every argument (at most 254) has cancels in the difference and is
// left out; the rest falls by half a step per step at most, so it is below 128 steps for LLRs of any size.
int q8BoxThresholds(float scale, uint8_t thr[256]) {
    int g[256];
    for (int t = 0; t < 256; t++) g[t] = (int)std::lround(scale * std::log1p(std::exp(-(double)t / scale)));
    const int low = g[254], steps = std::max(0, std::min(g[0] - low, 255));
    for (int k = 0; k < steps; k++) {
        int t = 0;
        while (t < 255 && g[t] > low + k) t++;
        thr[k] = (uint8_t)t;
    }
    return steps;
}
} // namespace

int LdpcCode::failedLayer(const float* llr) const {
    // sign bits, 360 to a group, twice in a row so that a rotation is a read from the middle
    constexpr int Z = kZ, W = 6;                          // 6 words of 64 bits hold a layer
    if (!q_ || groups_ * Z != k_) return 0;
    // the checks of the first layer straight from the input: with a few wrong bits one of them fails at once, and nothing needs packing
    for (int m = 0; m < Z; m++) {
        bool odd = llr[k_ + (size_t)m * q_] < 0;
        if (m > 0) odd ^= llr[k_ + (size_t)m * q_ - 1] < 0;      // the parity bit before it: the last layer's, one check earlier
        for (const Conn& c : layers_[0]) {
            const int at = m + kZ - c.shift;
            odd ^= llr[(size_t)c.group * kZ + (size_t)(at < kZ ? at : at - kZ)] < 0;
        }
        if (odd) return 0;
    }
    thread_local std::vector<uint64_t> sc;
    const size_t gw = 13;                                 // 720 bits and one word that a read may touch
    sc.assign((size_t)groups_ * gw + (size_t)q_ * W, 0);
    uint64_t* inf = sc.data();
    uint64_t* par = inf + (size_t)groups_ * gw;
    thread_local std::vector<uint8_t> neg;
    neg.resize((size_t)n_);
    {
        uint8_t* const o = neg.data();
        const int n = n_;                                 // (a byte written could be n_ itself, for all the compiler knows)
        for (int i = 0; i < n; i++) o[i] = llr[i] < 0;
    }
    for (int g = 0; g < groups_; g++) {
        uint64_t w[W] = {};
        const uint8_t* p = neg.data() + (size_t)g * Z;
        for (int m = 0; m < Z; m += 8) {                  // eight bytes of 0 and 1 -> eight bits
            uint64_t b = 0;
            for (int i = 0; i < 8; i++) b |= (uint64_t)p[m + i] << (8 * i);
            w[m >> 6] |= ((b * 0x0102040810204080ull) >> 56) << (m & 63);
        }
        ldpcDouble360(w, inf + (size_t)g * gw);
    }
    for (int m = 0; m < Z; m++) {
        const int q = q_;
        const uint8_t* p = neg.data() + k_ + (size_t)m * q;
        for (int r = 0; r < q; r++) par[(size_t)r * W + (size_t)(m >> 6)] |= (uint64_t)p[r] << (m & 63);
    }
    return failedLayerPacked(inf, par);
}

int LdpcCode::failedLayerPacked(const uint64_t* inf, const uint64_t* par) const {
    constexpr int W = 6;
    constexpr uint64_t kTop = (1ull << 40) - 1;           // 360 = 5 * 64 + 40
    for (int r = 0; r < q_; r++) {
        uint64_t a[W];
        const uint64_t* p = par + (size_t)r * W;
        if (r > 0) for (int i = 0; i < W; i++) a[i] = p[i] ^ p[i - W];
        else {
            const uint64_t* l = par + (size_t)(q_ - 1) * W;    // the parity bit before the first of each column: the last layer, one check later
            for (int i = 0; i < W; i++) a[i] = p[i] ^ (l[i] << 1 | (i ? l[i - 1] >> 63 : 0));
        }
        for (const Conn& c : layers_[(size_t)r]) {
            const int at = (kZ - c.shift) % kZ, sh = at & 63;
            const uint64_t* s = inf + (size_t)c.group * 13 + (at >> 6);
            for (int i = 0; i < W; i++) a[i] ^= s[i] >> sh | (s[i + 1] << 1) << (63 - sh);
        }
        uint64_t any = a[5] & kTop;
        for (int i = 0; i < 5; i++) any |= a[i];
        if (any) return r;
    }
    return -1;
}

DECT2_SIMD_MEMBER_BODY bool LdpcCode::decodeQ8Body(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, int* unsat, bool boxCorr) const {
    constexpr int Z = kZ, S = kLanes;
    const int q = q_, G = groups_;
    // at most 26/32: on the coarse 8-bit scale a weaker normalisation diverges near the threshold (16APSK 4/5 0.1 dB below table 13 with the
    // correction: 7 failed frames of 80 at 26/32 like the float decoder, 18 at 28/32). The float fallback keeps the caller's alpha.
    const int k32 = std::max(16, std::min(26, (int)std::lround(alpha * 32.f)));
    // the scale: the mean magnitude of the input becomes about 8 (the min-sum decoder does not care about the scale, only about the resolution)
    float part[16] = {}, sum = 0;       // sixteen sums side by side: one alone waits for itself at every step
    int at16 = 0;
    for (; at16 + 16 <= n_; at16 += 16) for (int l = 0; l < 16; l++) part[l] += std::fabs(llr[(size_t)(at16 + l)]);
    for (; at16 < n_; at16++) sum += std::fabs(llr[(size_t)at16]);
    for (float p : part) sum += p;
    const float scale = sum > 0 ? 16.f * (float)n_ / sum : 1.f;
    uint8_t thr[256];
    const int steps = boxCorr ? q8BoxThresholds(scale, thr) : 0;
    // An information group lives in a ring of 720 places (bit i at i and i + 360) of which a window of 360, from at[g] on, is up to date: a rotated group is
    // one straight read and one straight write. window() moves it for the next layer and copies only what the last one did not write there (copying all
    // of it right after the write waits for the write to finish: a third slower).
    // The rows of parity bits have a place in front (the neighbour of check 0) and room behind for the unused lanes.
    constexpr size_t kGroup = 2 * kZ + 48, kRow = 448, kFront = 32;
    struct Q8Scratch {
        std::vector<int8_t> inf, par, msg, L, quant;
        std::vector<size_t> base;
        std::vector<int> at;
        std::vector<const int8_t*> src;
    };
    thread_local Q8Scratch sc;
    sc.inf.resize((size_t)G * kGroup);
    sc.at.assign((size_t)G, 0);
    int* const at = sc.at.data();
    sc.par.resize((size_t)q * kRow);
    sc.quant.resize((size_t)n_);
    int8_t* const inf = sc.inf.data();
    int8_t* const par = sc.par.data();
    int8_t* const quant = sc.quant.data();
    q8Quantise(llr.data(), quant, n_, scale);
    auto P = [&](int r) { return par + (size_t)r * kRow + kFront; };
    for (int g = 0; g < G; g++) {
        std::memcpy(inf + (size_t)g * kGroup, quant + (size_t)g * Z, Z);
    }
    auto window = [&](int g, int to) {
        int8_t* const ring = inf + (size_t)g * kGroup;
        const int from = at[g];
        if (to > from) std::memcpy(ring + from + Z, ring + from, (size_t)(to - from));
        else if (to < from) std::memcpy(ring + to, ring + to + Z, (size_t)(from - to));
        at[g] = to;
        return ring + to;
    };
    for (int r = 0; r < q; r++) P(r)[-1] = kQMax;
    for (int m = 0; m < Z; m++) {
        const int8_t* s = quant + k_ + (size_t)q * m;
        for (int r = 0; r < q; r++) par[(size_t)r * kRow + kFront + (size_t)m] = s[r];
    }
    sc.base.resize((size_t)q + 1);
    auto& base = sc.base;
    base[0] = 0;
    size_t maxNc = 0;
    for (int r = 0; r < q; r++) {
        const size_t nc = layers_[(size_t)r].size() + 2;
        if (nc > maxNc) maxNc = nc;
        base[(size_t)r + 1] = base[(size_t)r] + nc * S;
    }
    sc.msg.assign(base[(size_t)q], 0);
    if (sc.L.size() < maxNc * S) sc.L.resize(maxNc * S);
    int8_t* const msg = sc.msg.data();
    int8_t* const L = sc.L.data();
    sc.src.resize(maxNc);
    const int8_t** const src = sc.src.data();
    alignas(64) int8_t min1[S], min2[S], idx1[S], sg[S];
    int it = 0, bad = 0;
    bool ok = false;
    // checks that fail, layer by layer (the 360 checks of a layer together: the sign bits of its variables, rotated, xor-ed); `all` false stops at the first
    auto syndrome = [&](bool all) {
        int n = 0;
        for (int r = 0; r < q; r++) {
            std::memcpy(sg, P(r), S);
            q8XorLanes(sg, r > 0 ? P(r - 1) : P(q - 1) - 1);
            for (const auto& c : layers_[(size_t)r]) q8XorLanes(sg, window(c.group, (Z - c.shift) % Z));
            n += q8Negative(sg);
            if (n && !all) return n;
        }
        return n;
    };
    for (; it < maxIter; it++) {
        for (int r = 0; r < q; r++) {
            const auto& cn = layers_[(size_t)r];
            const int ni = (int)cn.size(), nc = ni + 2;
            int8_t* mr = msg + base[(size_t)r];
            int8_t* const p0 = P(r);
            int8_t* const p1 = r > 0 ? P(r - 1) : P(q - 1) - 1;
            // (a group that a layer holds twice: moving its window leaves the first one readable)
            for (int j = 0; j < nc; j++)
                src[j] = j < ni ? window(cn[(size_t)j].group, (Z - cn[(size_t)j].shift) % Z) : j == ni ? p0 : p1;
            q8Input(src, mr, L, nc, min1, min2, idx1, sg);
            if (boxCorr) q8BoxCorr(min1, min2, thr, steps);
            q8Scale(min1, k32); q8Scale(min2, k32);
            for (int j = 0; j < nc; j++) {
                const int8_t* Lj = L + (size_t)j * S;
                int8_t* mj = mr + (size_t)j * S;
                if (j < ni) {
                    // (moves only when the layer holds the group twice)
                    q8Output(Lj, mj, window(cn[(size_t)j].group, (Z - cn[(size_t)j].shift) % Z), min1, min2, idx1, sg, (int8_t)j);
                } else {
                    int8_t* const dst = j == ni ? p0 : p1;
                    const int8_t keep = dst[Z];                         // of the row before check 0: its last bit, which no lane of this layer holds
                    q8Output(Lj, mj, dst, min1, min2, idx1, sg, (int8_t)j);
                    dst[Z] = keep;
                }
            }
            P(q - 1)[-1] = kQMax;
        }
        bad = syndrome(false);
        ok = bad == 0;
        if (ok) { it++; break; }
    }
    hard.resize((size_t)n_);
    uint8_t* const h = hard.data();
    for (int g = 0; g < G; g++) {
        const int8_t* s = window(g, 0);
        uint8_t* o = h + (size_t)g * Z;
        for (int i = 0; i < Z; i++) o[i] = (uint8_t)s[i] >> 7;
    }
    for (int m = 0; m < Z; m++) {
        uint8_t* o = h + k_ + (size_t)q * m;
        for (int r = 0; r < q; r++) o[r] = (uint8_t)par[(size_t)r * kRow + kFront + (size_t)m] >> 7;
    }
    if (iters) *iters = it;
    if (!ok) bad = syndrome(true);
    if (unsat) *unsat = bad;
    return ok;
}

#if defined(DECT2_X86_DISPATCH)
namespace {
static bool cpuHasAvx512bw() {
    static const bool v = [] {
        const char* o = getenv("ONAIR_SIMD");
        if (o && (!strcmp(o, "avx2") || !strcmp(o, "sse4") || !strcmp(o, "sse2") || !strcmp(o, "off"))) return false;
        __builtin_cpu_init();
        return __builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512bw") && __builtin_cpu_supports("avx512vl");
    }();
    return v;
}

#define DECT2_AVX512_TARGET __attribute__((target("avx512f,avx512bw,avx512vl")))

DECT2_AVX512_TARGET static inline void q8Sub512(int8_t* __restrict dst, const int8_t* __restrict src, const int8_t* __restrict mj, int n) {
    int m = 0;
    for (; m + 64 <= n; m += 64) {
        __m512i s = _mm512_loadu_si512(src + m);
        __m512i v = _mm512_loadu_si512(mj + m);
        _mm512_storeu_si512(dst + m, _mm512_sub_epi8(s, v));
    }
    if (m < n) {
        __mmask64 km = (~0ULL) >> (64 - (n - m));
        __m512i s = _mm512_maskz_loadu_epi8(km, src + m);
        __m512i v = _mm512_maskz_loadu_epi8(km, mj + m);
        _mm512_mask_storeu_epi8(dst + m, km, _mm512_sub_epi8(s, v));
    }
}

DECT2_AVX512_TARGET static inline void q8Xor512(int8_t* __restrict dst, const int8_t* __restrict src, int n) {
    int m = 0;
    for (; m + 64 <= n; m += 64) {
        __m512i d = _mm512_loadu_si512(dst + m);
        __m512i s = _mm512_loadu_si512(src + m);
        _mm512_storeu_si512(dst + m, _mm512_xor_si512(d, s));
    }
    if (m < n) {
        __mmask64 km = (~0ULL) >> (64 - (n - m));
        __m512i d = _mm512_maskz_loadu_epi8(km, dst + m);
        __m512i s = _mm512_maskz_loadu_epi8(km, src + m);
        _mm512_mask_storeu_epi8(dst + m, km, _mm512_xor_si512(d, s));
    }
}

DECT2_AVX512_TARGET static inline void q8Add512(int8_t* __restrict dst, const int8_t* __restrict inc, int n) {
    const __m512i vMax = _mm512_set1_epi8(kQMax);
    const __m512i vMin = _mm512_set1_epi8(-kQMax);
    int m = 0;
    for (; m + 64 <= n; m += 64) {
        __m512i d = _mm512_loadu_si512(dst + m);
        __m512i i = _mm512_loadu_si512(inc + m);
        __m512i v = _mm512_adds_epi8(d, i);
        v = _mm512_max_epi8(vMin, _mm512_min_epi8(vMax, v));
        _mm512_storeu_si512(dst + m, v);
    }
    if (m < n) {
        __mmask64 km = (~0ULL) >> (64 - (n - m));
        __m512i d = _mm512_maskz_loadu_epi8(km, dst + m);
        __m512i i = _mm512_maskz_loadu_epi8(km, inc + m);
        __m512i v = _mm512_adds_epi8(d, i);
        v = _mm512_max_epi8(vMin, _mm512_min_epi8(vMax, v));
        _mm512_mask_storeu_epi8(dst + m, km, v);
    }
}

DECT2_AVX512_TARGET static inline int q8Syndrome512(int q, const std::vector<std::vector<LdpcCode::Conn>>& layers,
                                                    const int8_t* inf, const int8_t* par, int8_t* acc, bool all) {
    constexpr int Z = 360;
    constexpr uint64_t kTail40 = (1ULL << 40) - 1;
    auto P = [&](int r) { return par + (size_t)r * (Z + 1) + 1; };
    int cnt = 0;
    for (int r = 0; r < q; r++) {
        const auto& cn = layers[(size_t)r];
        std::copy_n(P(r), Z, acc);
        if (r > 0) q8Xor512(acc, P(r - 1), Z);
        else q8Xor512(acc + 1, P(q - 1), Z - 1);
        for (const auto& c : cn) {
            const int8_t* src = inf + (size_t)c.group * Z;
            q8Xor512(acc + c.shift, src, Z - c.shift);
            q8Xor512(acc, src + (Z - c.shift), c.shift);
        }
        for (int m = 0; m < 320; m += 64) cnt += __builtin_popcountll(_mm512_movepi8_mask(_mm512_load_si512(acc + m)));
        cnt += __builtin_popcountll(_mm512_movepi8_mask(_mm512_load_si512(acc + 320)) & kTail40);
        if (cnt && !all) return cnt;
    }
    return cnt;
}

// 64-byte aligned stride (384 = 6 * 64) for Z = 360 so inner accumulate/apply loops have zero tail masking
DECT2_AVX512_TARGET static bool decodeQ8Avx512(int q, int G, int n, int k, const std::vector<std::vector<LdpcCode::Conn>>& layers,
                                              const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard,
                                              int* iters, float alpha, int* unsat, bool boxCorr) {
    constexpr int Z = 360, S = 384;
    const int k32 = std::max(16, std::min(26, (int)std::lround(alpha * 32.f)));
    float sum = 0;
    for (int i = 0; i < n; i++) sum += std::fabs(llr[(size_t)i]);
    const float scale = sum > 0 ? 16.f * (float)n / sum : 1.f;
    auto quant = [&](float v) { const float t = std::nearbyint(v * scale); return (int8_t)(t > kQMsg ? kQMsg : (t < -kQMsg ? -kQMsg : t)); };
    int g[256] = {0};
    if (boxCorr) for (int t = 0; t < 256; t++) g[t] = (int)std::lround(scale * std::log1p(std::exp(-(double)t / scale)));

    struct Scratch512 {
        std::vector<int8_t> inf, par, msg, L;
        std::vector<size_t> base;
    };
    thread_local Scratch512 sc;
    sc.inf.resize((size_t)G * Z);
    sc.par.resize((size_t)q * (Z + 1));
    auto& inf = sc.inf;
    auto& par = sc.par;
    auto P = [&](int r) { return par.data() + (size_t)r * (Z + 1) + 1; };
    for (int i = 0; i < G * Z; i++) inf[(size_t)i] = quant(llr[(size_t)i]);
    for (int r = 0; r < q; r++) {
        int8_t* p = P(r);
        p[-1] = kQMax;
        for (int m = 0; m < Z; m++) p[m] = quant(llr[(size_t)(k + r + q * m)]);
    }
    sc.base.resize((size_t)q + 1);
    auto& base = sc.base;
    base[0] = 0;
    size_t maxNc = 0;
    for (int r = 0; r < q; r++) {
        const size_t nc = layers[(size_t)r].size() + 2;
        if (nc > maxNc) maxNc = nc;
        base[(size_t)r + 1] = base[(size_t)r] + nc * S;
    }
    sc.msg.assign(base[(size_t)q], 0);
    if (sc.L.size() < maxNc * S) sc.L.resize(maxNc * S);
    auto& msg = sc.msg;
    auto& L = sc.L;
    alignas(64) int8_t inc[S], min1[S], min2[S], idx1[S], sg[S], acc[S];
    int it = 0, bad = 0;
    bool ok = false;

    const __m512i v127 = _mm512_set1_epi8(127);
    const __m512i vNeg1 = _mm512_set1_epi8(-1);
    const __m512i vZero = _mm512_setzero_si512();
    const __m512i vQMsg = _mm512_set1_epi8(kQMsg);
    const __m512i vScale16 = _mm512_set1_epi16((int16_t)(k32 * 1024));

    for (; it < maxIter; it++) {
        for (int r = 0; r < q; r++) {
            const auto& cn = layers[(size_t)r];
            const int nc = (int)cn.size() + 2;
            int8_t* mr = msg.data() + base[(size_t)r];
            for (int m = 0; m < S; m += 64) {
                _mm512_store_si512(min1 + m, v127);
                _mm512_store_si512(min2 + m, v127);
                _mm512_store_si512(idx1 + m, vNeg1);
                _mm512_store_si512(sg + m, vZero);
            }
            for (int j = 0; j < nc; j++) {
                int8_t* Lj = L.data() + (size_t)j * S;
                const int8_t* mj = mr + (size_t)j * S;
                if (j < (int)cn.size()) {
                    const int8_t* src = inf.data() + (size_t)cn[(size_t)j].group * Z;
                    const int s = cn[(size_t)j].shift;
                    q8Sub512(Lj + s, src, mj + s, Z - s);
                    q8Sub512(Lj, src + (Z - s), mj, s);
                } else {
                    const int8_t* src = (j == (int)cn.size()) ? P(r) : (r > 0 ? P(r - 1) : P(q - 1) - 1);
                    q8Sub512(Lj, src, mj, Z);
                }
                const __m512i vj = _mm512_set1_epi8((int8_t)j);
                for (int m = 0; m < S; m += 64) {
                    __m512i x = _mm512_loadu_si512(Lj + m);
                    __m512i a = _mm512_abs_epi8(x);
                    __m512i m1 = _mm512_load_si512(min1 + m);
                    __m512i m2 = _mm512_load_si512(min2 + m);
                    __mmask64 lt = _mm512_cmplt_epi8_mask(a, m1);
                    _mm512_store_si512(min2 + m, _mm512_mask_mov_epi8(_mm512_min_epi8(a, m2), lt, m1));
                    _mm512_store_si512(min1 + m, _mm512_mask_mov_epi8(m1, lt, a));
                    _mm512_store_si512(idx1 + m, _mm512_mask_mov_epi8(_mm512_load_si512(idx1 + m), lt, vj));
                    _mm512_store_si512(sg + m, _mm512_xor_si512(_mm512_load_si512(sg + m), x));
                }
            }
            if (boxCorr) {
                for (int m = 0; m < Z; m++) {
                    const int x = min1[m], y = min2[m];
                    const int c = x + g[(x + y) & 255] - g[(y - x) & 255];
                    min1[m] = (int8_t)(c > 0 ? c : 0);
                }
            }
            for (int8_t* v : {min1, min2})                 // the normalisation and the limit of a message, once per check
                for (int m = 0; m < S; m += 64) {
                    const __m512i mag8 = _mm512_load_si512(v + m);
                    const __m512i lo16 = _mm512_mulhrs_epi16(_mm512_cvtepu8_epi16(_mm512_castsi512_si256(mag8)), vScale16);
                    const __m512i hi16 = _mm512_mulhrs_epi16(_mm512_cvtepu8_epi16(_mm512_extracti64x4_epi64(mag8, 1)), vScale16);
                    const __m512i mag = _mm512_inserti64x4(_mm512_castsi256_si512(_mm512_cvtepi16_epi8(lo16)), _mm512_cvtepi16_epi8(hi16), 1);
                    _mm512_store_si512(v + m, _mm512_min_epi8(mag, vQMsg));
                }
            for (int j = 0; j < nc; j++) {
                const int8_t* Lj = L.data() + (size_t)j * S;
                int8_t* mj = mr + (size_t)j * S;
                const __m512i vj = _mm512_set1_epi8((int8_t)j);
                for (int m = 0; m < S; m += 64) {
                    __m512i x = _mm512_loadu_si512(Lj + m);
                    __m512i m1 = _mm512_load_si512(min1 + m);
                    __m512i m2 = _mm512_load_si512(min2 + m);
                    __mmask64 eq = _mm512_cmpeq_epi8_mask(_mm512_load_si512(idx1 + m), vj);
                    const __m512i mag = _mm512_mask_mov_epi8(m1, eq, m2);
                    __mmask64 neg = _mm512_movepi8_mask(_mm512_xor_si512(_mm512_load_si512(sg + m), x));
                    __m512i nm = _mm512_mask_sub_epi8(mag, neg, vZero, mag);
                    __m512i om = _mm512_loadu_si512(mj + m);
                    _mm512_store_si512(inc + m, _mm512_sub_epi8(nm, om));
                    _mm512_storeu_si512(mj + m, nm);
                }
                if (j < (int)cn.size()) {
                    int8_t* dst = inf.data() + (size_t)cn[(size_t)j].group * Z;
                    const int s = cn[(size_t)j].shift;
                    q8Add512(dst, inc + s, Z - s);
                    q8Add512(dst + (Z - s), inc, s);
                } else {
                    int8_t* dst = (j == (int)cn.size()) ? P(r) : (r > 0 ? P(r - 1) : P(q - 1) - 1);
                    q8Add512(dst, inc, Z);
                }
            }
            P(q - 1)[-1] = kQMax;
        }
        bad = q8Syndrome512(q, layers, inf.data(), par.data(), acc, false);
        ok = bad == 0;
        if (ok) { it++; break; }
    }
    hard.assign((size_t)n, 0);
    for (int i = 0; i < G * Z; i++) hard[(size_t)i] = inf[(size_t)i] < 0;
    for (int r = 0; r < q; r++) for (int m = 0; m < Z; m++) hard[(size_t)(k + r + q * m)] = P(r)[m] < 0;
    if (iters) *iters = it;
    if (!ok) bad = q8Syndrome512(q, layers, inf.data(), par.data(), acc, true);
    if (unsat) *unsat = bad;
    return ok;
}
} // namespace

DECT2_AVX2_TARGET bool LdpcCode::decodeQ8Avx2(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, int* unsat, bool boxCorr) const {
    return decodeQ8Body(llr, maxIter, hard, iters, alpha, unsat, boxCorr);
}
#endif

bool LdpcCode::decodeFast8(const std::vector<float>& llr, int maxIter, std::vector<uint8_t>& hard, int* iters, float alpha, bool boxCorr, bool floatFallback) const {
    int unsat = 0, it8 = 0;
    // A strong signal: the signs of the input satisfy every check already, there is nothing to correct (one look over the checks counts as an iteration)
    if (maxIter > 0 && failedLayer(llr.data()) < 0) {
        hard.resize((size_t)n_);
        for (int i = 0; i < n_; i++) hard[(size_t)i] = llr[(size_t)i] < 0;
        if (iters) *iters = 1;
        return true;
    }
#if defined(DECT2_X86_DISPATCH)
    bool ok = cpuHasAvx512bw() ? decodeQ8Avx512(q_, groups_, n_, k_, layers_, llr, maxIter, hard, &it8, alpha, &unsat, boxCorr)
            : (cpuHasAvx2() ? decodeQ8Avx2(llr, maxIter, hard, &it8, alpha, &unsat, boxCorr)
                            : decodeQ8Body(llr, maxIter, hard, &it8, alpha, &unsat, boxCorr));
#else
    bool ok = decodeQ8Body(llr, maxIter, hard, &it8, alpha, &unsat, boxCorr);
#endif
    if (iters) *iters = it8;
    // the float decoder only for a frame that is close: a damaged one has a large part of its checks unsatisfied
    if (!ok && floatFallback && unsat * 2 <= m_) {
        int it = 0;
        ok = decodeFast(llr, maxIter, hard, &it, alpha, boxCorr);
        if (iters) *iters = it8 + it;
    }
    return ok;
}

} // namespace dect2
