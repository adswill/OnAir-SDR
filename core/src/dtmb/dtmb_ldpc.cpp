// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DTMB LDPC codes, BCH, 4QAM-NR decoding (see dtmb_ldpc.h).
#include "dect2/dtmb/dtmb_ldpc.h"
#include "dect2/dsp/minsum_corr.h"
#include "dect2/dsp/simd.h"
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#ifdef __ARM_NEON
#include <arm_neon.h>
#define DTMB_LDPC_FIXED 1
#elif defined(DECT2_X86_DISPATCH)
#include <immintrin.h>
#define DTMB_LDPC_FIXED 1        // with AVX2, see Decoder::hasFixedPoint
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace dect2::dtmb {

namespace {
constexpr uint64_t kMaskHi = 0x7FFFFFFFFFFFFFFFull;   // a block has 127 bits: 64 in lo, 63 in hi

struct Bits { uint64_t lo = 0, hi = 0; };

// result bit i = v bit (i + s) mod 127
inline Bits rotr(Bits v, int s) {
    if (s == 0) return v;
    Bits a, b;
    if (s < 64) { a.lo = (v.lo >> s) | (v.hi << (64 - s)); a.hi = v.hi >> s; }
    else { a.lo = v.hi >> (s - 64); a.hi = 0; }
    const int t = 127 - s;
    if (t < 64) { b.hi = (v.hi << t) | (v.lo >> (64 - t)); b.lo = v.lo << t; }
    else { b.hi = v.lo << (t - 64); b.lo = 0; }
    Bits r;
    r.lo = a.lo | b.lo;
    r.hi = (a.hi | b.hi) & kMaskHi;
    return r;
}
inline Bits operator^(Bits a, Bits b) { return Bits{a.lo ^ b.lo, a.hi ^ b.hi}; }
inline bool zero(Bits a) { return (a.lo | a.hi) == 0; }
inline int bitAt(const Bits& v, int i) { return i < 64 ? (int)((v.lo >> i) & 1) : (int)((v.hi >> (i - 64)) & 1); }

#ifdef __ARM_NEON
// one bit per lane of a 0 / 255 mask
inline uint32_t laneMask(uint8x16_t m) {
    static const uint8_t kBit[16] = {1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128};
    const uint8x16_t n = vandq_u8(m, vld1q_u8(kBit));
    uint8x8_t s = vpadd_u8(vget_low_u8(n), vget_high_u8(n));
    s = vpadd_u8(s, s);
    s = vpadd_u8(s, s);
    return vget_lane_u16(vreinterpret_u16_u8(s), 0);
}
#endif

// bit i of w = x[i] is negative, for kLdpcSent values
void signBits(const float* x, uint64_t* w) {
    for (int g = 0; g < kLdpcSent / 16; g++) {
        uint32_t m = 0;
#if defined(__SSE2__)
        const __m128 z = _mm_setzero_ps();
        const __m128i lo = _mm_packs_epi32(_mm_castps_si128(_mm_cmplt_ps(_mm_loadu_ps(x + g * 16), z)), _mm_castps_si128(_mm_cmplt_ps(_mm_loadu_ps(x + g * 16 + 4), z)));
        const __m128i hi = _mm_packs_epi32(_mm_castps_si128(_mm_cmplt_ps(_mm_loadu_ps(x + g * 16 + 8), z)), _mm_castps_si128(_mm_cmplt_ps(_mm_loadu_ps(x + g * 16 + 12), z)));
        m = (uint32_t)_mm_movemask_epi8(_mm_packs_epi16(lo, hi));
#elif defined(__ARM_NEON)
        const float32x4_t z = vdupq_n_f32(0.f);
        const uint16x8_t lo = vcombine_u16(vmovn_u32(vcltq_f32(vld1q_f32(x + g * 16), z)), vmovn_u32(vcltq_f32(vld1q_f32(x + g * 16 + 4), z)));
        const uint16x8_t hi = vcombine_u16(vmovn_u32(vcltq_f32(vld1q_f32(x + g * 16 + 8), z)), vmovn_u32(vcltq_f32(vld1q_f32(x + g * 16 + 12), z)));
        m = laneMask(vcombine_u8(vmovn_u16(lo), vmovn_u16(hi)));
#else
        for (int i = 0; i < 16; i++) m |= (uint32_t)(x[g * 16 + i] < 0.f) << i;
#endif
        if ((g & 3) == 0) w[g >> 2] = 0;
        w[g >> 2] |= (uint64_t)m << (16 * (g & 3));
    }
}

#ifdef DTMB_LDPC_FIXED
// 16 bit fixed point. The channel values are scaled so that their mean magnitude is kMeanQ (min-sum does not depend on the scale), the totals
// are clipped at kClipQ (62 times the mean, far above their useful range, see the float clip below) and the magnitudes entering a check at the
// same value, so that total minus old message stays inside 16 bits.
constexpr float kMeanQ = 256.f;    // 64 rounds the weak bits of 64QAM too coarsely: up to 0.03 dB
constexpr int16_t kClipQ = 16000;
constexpr float kWeakQ = 2.f;     // channel values under this many steps have lost their strength to the rounding, see Decoder::fixedUnfit
constexpr int kColQ = 256;        // values kept per column: its 127 totals twice in a row and two spare

// hard decisions of one column: bit i = total i is negative
DECT2_AVX2_TARGET void packSigns(const int16_t* u, uint64_t w[2]) {
    w[0] = w[1] = 0;
#ifdef __ARM_NEON
    const int16x8_t z = vdupq_n_s16(0);
    for (int g = 0; g < 8; g++) w[g >> 2] |= (uint64_t)laneMask(vcombine_u8(vmovn_u16(vcltq_s16(vld1q_s16(u + g * 16), z)), vmovn_u16(vcltq_s16(vld1q_s16(u + g * 16 + 8), z)))) << (16 * (g & 3));
#else
    for (int g = 0; g < 8; g++) {
        const __m128i v = _mm_packs_epi16(_mm_loadu_si128((const __m128i*)(u + g * 16)), _mm_loadu_si128((const __m128i*)(u + g * 16 + 8)));
        w[g >> 2] |= (uint64_t)(uint32_t)_mm_movemask_epi8(v) << (16 * (g & 3));
    }
#endif
}

#ifndef __ARM_NEON
// (functions, not lambdas: the function pointer conversion GCC adds to a lambda does not take over its target attribute)
DECT2_AVX2_TARGET inline __m256i get(const int16_t* p) { return _mm256_loadu_si256((const __m256i*)p); }
DECT2_AVX2_TARGET inline void put(int16_t* p, __m256i v) { _mm256_storeu_si256((__m256i*)p, v); }
#endif

// One block row. col[b]: the column of edge b, its 127 totals twice in a row, turned so that check i takes the value at i + off[b]; it is left
// turned to the order of this row (value i belongs to check i), so that an edge costs one unaligned read and no copy. r: the check messages,
// 128 lanes an edge, lane 127 repeating lane 0. q: room for deg edges.
DECT2_AVX2_TARGET void checkRowQ(int16_t* const* col, const int* off, int16_t* r, int16_t* q, int deg, int16_t alphaQ15) {
    int16_t least[128], m1[128], m2[128], sg[128];   // smallest magnitude, the two scaled ones, product of the signs
#ifdef __ARM_NEON
    const int16x8_t hi = vdupq_n_s16(kClipQ), lo = vdupq_n_s16(-kClipQ);
    for (int i = 0; i < 128; i += 8) {
        int16x8_t min1 = hi, min2 = hi, s = vdupq_n_s16(0);
        for (int b = 0; b < deg; b++) {
            const int16x8_t v = vqsubq_s16(vld1q_s16(col[b] + off[b] + i), vld1q_s16(r + b * 128 + i));
            vst1q_s16(q + b * 128 + i, v);
            const int16x8_t a = vqabsq_s16(v);
            min2 = vminq_s16(min2, vmaxq_s16(a, min1));
            min1 = vminq_s16(min1, a);
            s = veorq_s16(s, v);
        }
        vst1q_s16(least + i, min1); vst1q_s16(sg + i, s);
        vst1q_s16(m1 + i, vqrdmulhq_n_s16(min1, alphaQ15)); vst1q_s16(m2 + i, vqrdmulhq_n_s16(min2, alphaQ15));
    }
    for (int b = 0; b < deg; b++) {
        int16_t* c = col[b];
        for (int i = 0; i < 128; i += 8) {
            const int16x8_t v = vld1q_s16(q + b * 128 + i);
            const int16x8_t m = vbslq_s16(vceqq_s16(vqabsq_s16(v), vld1q_s16(least + i)), vld1q_s16(m2 + i), vld1q_s16(m1 + i));
            const int16x8_t sign = vshrq_n_s16(veorq_s16(vld1q_s16(sg + i), v), 15);
            const int16x8_t msg = vsubq_s16(veorq_s16(m, sign), sign), t = vmaxq_s16(lo, vminq_s16(hi, vqaddq_s16(v, msg)));
            vst1q_s16(r + b * 128 + i, msg);
            vst1q_s16(c + i, t);
            vst1q_s16(q + b * 128 + i, t);
        }
        std::memcpy(c + kLdpcZ, q + b * 128, 128 * sizeof(int16_t));
    }
#else
    const __m256i hi = _mm256_set1_epi16(kClipQ), lo = _mm256_set1_epi16(-kClipQ), al = _mm256_set1_epi16(alphaQ15);
    for (int i = 0; i < 128; i += 16) {
        __m256i min1 = hi, min2 = hi, s = _mm256_setzero_si256();
        for (int b = 0; b < deg; b++) {
            const __m256i v = _mm256_subs_epi16(get(col[b] + off[b] + i), get(r + b * 128 + i));
            put(q + b * 128 + i, v);
            const __m256i a = _mm256_abs_epi16(v);
            min2 = _mm256_min_epi16(min2, _mm256_max_epi16(a, min1));
            min1 = _mm256_min_epi16(min1, a);
            s = _mm256_xor_si256(s, v);
        }
        put(least + i, min1); put(sg + i, s);
        put(m1 + i, _mm256_mulhrs_epi16(min1, al)); put(m2 + i, _mm256_mulhrs_epi16(min2, al));
    }
    for (int b = 0; b < deg; b++) {
        int16_t* c = col[b];
        for (int i = 0; i < 128; i += 16) {
            const __m256i v = get(q + b * 128 + i);
            const __m256i m = _mm256_blendv_epi8(get(m1 + i), get(m2 + i), _mm256_cmpeq_epi16(_mm256_abs_epi16(v), get(least + i)));
            const __m256i sign = _mm256_srai_epi16(_mm256_xor_si256(get(sg + i), v), 15);
            const __m256i msg = _mm256_sub_epi16(_mm256_xor_si256(m, sign), sign), t = _mm256_max_epi16(lo, _mm256_min_epi16(hi, _mm256_adds_epi16(v, msg)));
            put(r + b * 128 + i, msg);
            put(c + i, t);
            put(c + kLdpcZ + i, t);
        }
    }
#endif
}
#endif
} // namespace

// ---------------------------------------------------------------- LDPC
LdpcCode::LdpcCode(Rate r) : rate_(r) {
    int n = 0, rows = 0;
    const LdpcBlock* b = ldpcBlocks(r, n, rows);
    blocks_.assign(b, b + n);
    c_ = rows;
    e_ = 59 - rows;
    rows_.assign((size_t)c_, {});
    for (const LdpcBlock& k : blocks_) rows_[k.row].push_back(Edge{k.col, k.shift});
    edgeBase_.assign((size_t)c_ + 1, 0);
    for (int i = 0; i < c_; i++) edgeBase_[(size_t)i + 1] = edgeBase_[(size_t)i] + (int)rows_[(size_t)i].size();
    qc_.z = kLdpcZ; qc_.blockRows = c_; qc_.blockCols = 59; qc_.punctured = 5; qc_.clip = 1000.f;
    qc_.giveUpIter[0] = 4; qc_.giveUpDiv[0] = 4; qc_.giveUpIter[1] = 12; qc_.giveUpDiv[1] = 5;   // as in Decoder::decodeBody
    qc_.rowStart.assign(1, 0);
    for (const auto& row : rows_) {
        for (const Edge& e : row) { qc_.col.push_back(e.col); qc_.shift.push_back(e.shift); }
        qc_.rowStart.push_back((int)qc_.col.size());
    }
    // a row with one edge to block column 0, which holds the five punctured bits (see Decoder::cleanWord)
    for (int i = 0; i < c_ && puncRow_ < 0; i++) {
        int n = 0;
        for (const Edge& e : rows_[(size_t)i]) if (e.col == 0) { n++; puncShift_ = e.shift; }
        if (n == 1) puncRow_ = i;
    }
    planEncoder();
}

// Parity part D of H = [D | C]: find an order in which each block row yields one new unknown block; the few that cannot be peeled
// (the gap, three blocks for these codes) are solved at the end from the rows that were not used, with a small dense GF(2) inverse.
void LdpcCode::planEncoder() {
    std::vector<char> solved((size_t)c_, 0), used((size_t)c_, 0);
    gap_.clear(); order_.clear(); left_.clear();
    int nSolved = 0;
    while (nSolved < c_) {
        bool progress = true;
        while (progress) {
            progress = false;
            for (int r = 0; r < c_; r++) {
                if (used[(size_t)r]) continue;
                int unknown = -1, count = 0;
                for (const Edge& e : rows_[(size_t)r]) if (e.col < c_ && !solved[(size_t)e.col]) { unknown = e.col; count++; }
                if (count == 1) { solved[(size_t)unknown] = 1; used[(size_t)r] = 1; order_.push_back({r, unknown}); nSolved++; progress = true; }
            }
        }
        if (nSolved >= c_) break;
        std::vector<int> cnt((size_t)c_, 0);
        for (int r = 0; r < c_; r++) {
            if (used[(size_t)r]) continue;
            for (const Edge& e : rows_[(size_t)r]) if (e.col < c_ && !solved[(size_t)e.col]) cnt[(size_t)e.col]++;
        }
        int best = -1;
        for (int j = 0; j < c_; j++) if (!solved[(size_t)j] && (best < 0 || cnt[(size_t)j] > cnt[(size_t)best])) best = j;
        gap_.push_back(best); solved[(size_t)best] = 1; nSolved++;
    }
    for (int r = 0; r < c_; r++) if (!used[(size_t)r]) left_.push_back(r);
    const int G = (int)gap_.size();
    if ((int)left_.size() != G || G * kLdpcZ > 384) throw std::runtime_error("DTMB LDPC: encoder plan failed");
    // gap matrix: residual of the left rows for each unit vector of the gap blocks, with an all-zero message
    const int bitsN = G * kLdpcZ;
    std::vector<std::vector<uint64_t>> aug((size_t)bitsN, std::vector<uint64_t>(12, 0));   // [A | I], 6 words each
    std::vector<Blk> zeroS((size_t)c_), g((size_t)G), p, resid;
    for (int cj = 0; cj < bitsN; cj++) {
        for (auto& x : g) x = Blk{0, 0};
        const int gi = cj / kLdpcZ, bit = cj % kLdpcZ;
        if (bit < 64) g[(size_t)gi].lo = 1ull << bit; else g[(size_t)gi].hi = 1ull << (bit - 64);
        run(zeroS, g, p, resid);
        for (int li = 0; li < G; li++) {
            Bits v{resid[(size_t)li].lo, resid[(size_t)li].hi};
            for (int i = 0; i < kLdpcZ; i++) if (bitAt(v, i)) { const int ri = li * kLdpcZ + i; aug[(size_t)ri][(size_t)(cj / 64)] |= 1ull << (cj % 64); }
        }
    }
    for (int i = 0; i < bitsN; i++) aug[(size_t)i][(size_t)(6 + i / 64)] |= 1ull << (i % 64);
    for (int col = 0; col < bitsN; col++) {
        int piv = -1;
        for (int r = col; r < bitsN; r++) if ((aug[(size_t)r][(size_t)(col / 64)] >> (col % 64)) & 1) { piv = r; break; }
        if (piv < 0) throw std::runtime_error("DTMB LDPC: gap matrix is singular");
        std::swap(aug[(size_t)piv], aug[(size_t)col]);
        for (int r = 0; r < bitsN; r++) {
            if (r != col && ((aug[(size_t)r][(size_t)(col / 64)] >> (col % 64)) & 1))
                for (int w = 0; w < 12; w++) aug[(size_t)r][(size_t)w] ^= aug[(size_t)col][(size_t)w];
        }
    }
    ainv_.assign((size_t)bitsN, std::vector<uint64_t>(6, 0));
    for (int i = 0; i < bitsN; i++) for (int w = 0; w < 6; w++) ainv_[(size_t)i][(size_t)w] = aug[(size_t)i][(size_t)(6 + w)];
}

// Solves the pivot rows in order for the unknown parity blocks, given the syndrome contribution s of the information blocks and values for the gap
// blocks; resid receives the sums of the rows that were not used (zero when the gap values are right).
void LdpcCode::run(const std::vector<Blk>& s, const std::vector<Blk>& g, std::vector<Blk>& p, std::vector<Blk>& resid) const {
    p.assign((size_t)c_, Blk{0, 0});
    for (size_t i = 0; i < gap_.size(); i++) p[(size_t)gap_[i]] = g[i];
    for (const auto& step : order_) {
        const int r = step.first, j = step.second;
        Bits acc{s[(size_t)r].lo, s[(size_t)r].hi};
        int sj = 0;
        for (const Edge& e : rows_[(size_t)r]) {
            if (e.col >= c_) continue;
            if (e.col == j) { sj = e.shift; continue; }
            acc = acc ^ rotr(Bits{p[(size_t)e.col].lo, p[(size_t)e.col].hi}, e.shift);
        }
        const Bits v = rotr(acc, (kLdpcZ - sj) % kLdpcZ);
        p[(size_t)j] = Blk{v.lo, v.hi};
    }
    resid.assign(left_.size(), Blk{0, 0});
    for (size_t li = 0; li < left_.size(); li++) {
        const int r = left_[li];
        Bits acc{s[(size_t)r].lo, s[(size_t)r].hi};
        for (const Edge& e : rows_[(size_t)r]) if (e.col < c_) acc = acc ^ rotr(Bits{p[(size_t)e.col].lo, p[(size_t)e.col].hi}, e.shift);
        resid[li] = Blk{acc.lo, acc.hi};
    }
}

void LdpcCode::encode(const uint8_t* info, uint8_t* sent) const {
    std::vector<uint8_t> w((size_t)kLdpcVars);
    encodeFull(info, w.data());
    std::memcpy(sent, w.data() + 5, (size_t)(kLdpcVars - 5));
}

void LdpcCode::encodeFull(const uint8_t* info, uint8_t* word) const {
    std::vector<Bits> m((size_t)e_);
    for (int j = 0; j < e_; j++) {
        Bits b;
        const uint8_t* x = info + (size_t)j * kLdpcZ;   // no branch on the (random) bits: it was mispredicted every other time
        for (int i = 0; i < 64; i++) b.lo |= (uint64_t)(x[i] != 0) << i;
        for (int i = 64; i < kLdpcZ; i++) b.hi |= (uint64_t)(x[i] != 0) << (i - 64);
        m[(size_t)j] = b;
    }
    std::vector<Blk> s((size_t)c_, Blk{0, 0});
    for (int r = 0; r < c_; r++) {
        Bits acc;
        for (const Edge& e : rows_[(size_t)r]) if (e.col >= c_) acc = acc ^ rotr(m[(size_t)(e.col - c_)], e.shift);
        s[(size_t)r] = Blk{acc.lo, acc.hi};
    }
    const int G = (int)gap_.size();
    std::vector<Blk> g((size_t)G, Blk{0, 0}), p, resid;
    run(s, g, p, resid);
    // gap values: ainv * resid
    std::vector<uint64_t> bvec(6, 0);
    for (int li = 0; li < G; li++) {
        Bits v{resid[(size_t)li].lo, resid[(size_t)li].hi};
        for (int i = 0; i < kLdpcZ; i++) if (bitAt(v, i)) { const int ri = li * kLdpcZ + i; bvec[(size_t)(ri / 64)] |= 1ull << (ri % 64); }
    }
    for (int gi = 0; gi < G; gi++) {
        Bits v;
        for (int i = 0; i < kLdpcZ; i++) {
            const auto& row = ainv_[(size_t)(gi * kLdpcZ + i)];
            uint64_t acc = 0;
            for (int w = 0; w < 6; w++) acc ^= row[(size_t)w] & bvec[(size_t)w];
            acc ^= acc >> 32; acc ^= acc >> 16; acc ^= acc >> 8; acc ^= acc >> 4; acc ^= acc >> 2; acc ^= acc >> 1;   // the parity (popcount is a call on the x86-64 baseline)
            (i < 64 ? v.lo : v.hi) |= (acc & 1) << (i & 63);
        }
        g[(size_t)gi] = Blk{v.lo, v.hi};
    }
    run(s, g, p, resid);
    int t = 0;
    for (int j = 0; j < c_; j++) {
        const uint64_t lo = p[(size_t)j].lo, hi = p[(size_t)j].hi;
        for (int i = 0; i < 64; i++) word[t++] = (uint8_t)((lo >> i) & 1);
        for (int i = 64; i < kLdpcZ; i++) word[t++] = (uint8_t)((hi >> (i - 64)) & 1);
    }
    std::memcpy(word + t, info, (size_t)e_ * kLdpcZ);
}

int LdpcCode::syndromeWeight(const uint8_t* word) const {
    int bad = 0;
    for (int r = 0; r < c_; r++) for (int i = 0; i < kLdpcZ; i++) {
        int x = 0;
        for (const Edge& e : rows_[(size_t)r]) x ^= word[e.col * kLdpcZ + (i + e.shift) % kLdpcZ];
        bad += x;
    }
    return bad;
}

LdpcCode::Decoder::Decoder(const LdpcCode& code) : code_(code) {
    lv_.assign(59 * 128, 0.f);
    r_.assign((size_t)code.blocks_.size() * 128, 0.f);
    size_t maxDeg = 0;
    for (const auto& r : code.rows_) maxDeg = std::max(maxDeg, r.size());
    q_.assign(maxDeg * 128, 0.f);
    hard_.assign(59 * 2, 0);
#ifdef DTMB_LDPC_FIXED
    lv16_.assign(59 * (size_t)kColQ, 0);
    r16_.assign(r_.size(), 0);
    q16_.assign(q_.size(), 0);
#endif
}

bool LdpcCode::Decoder::hasFixedPoint() {
#if defined(DECT2_X86_DISPATCH)
    return cpuHasAvx2();
#elif defined(DTMB_LDPC_FIXED)
    return true;
#else
    return false;
#endif
}

// The word whose hard decisions are already right (any signal with a few dB in hand) needs no iteration. Its five punctured bits are not in the
// input: with them left at zero 31 words in 32 fail the checks, so they are first solved from a row that holds each of them once. The rows are
// then checked with those values, the rest of that row included.
bool LdpcCode::Decoder::cleanWord(const float* llr, uint8_t* info) {
    if (code_.puncRow_ < 0) return false;
    constexpr int Z = kLdpcZ, kWords = kLdpcSent / 64 + 3;
    uint64_t w[kWords] = {};
    signBits(llr, w);
    for (int k = kWords - 1; k > 0; k--) w[k] = (w[k] << 5) | (w[k - 1] >> 59);   // the punctured bits in front, as zeros
    w[0] <<= 5;
    Bits h[59];
    for (int col = 0; col < 59; col++) {
        const int at = col * Z, k = at >> 6, sh = at & 63;
        auto word = [&](int j) { return sh ? (w[k + j] >> sh) | (w[k + j + 1] << (64 - sh)) : w[k + j]; };
        h[col] = Bits{word(0), word(1) & kMaskHi};
    }
    auto rowSum = [&](int row) {
        Bits acc;
        for (const Edge& ed : code_.rows_[(size_t)row]) acc = acc ^ rotr(h[ed.col], ed.shift);
        return acc;
    };
    h[0].lo |= rotr(rowSum(code_.puncRow_), (Z - code_.puncShift_) % Z).lo & 31u;
    for (int row = 0; row < code_.c_; row++) if (!zero(rowSum(row))) return false;
    const float* x = llr + code_.c_ * Z - 5;
    for (int i = 0; i < code_.e_ * Z; i++) info[i] = (uint8_t)(x[i] < 0.f);
    return true;
}

#ifdef DTMB_LDPC_FIXED
// The fixed point decoder: the schedule and the stopping rules of the float one below, columns kept turned to the last row that used them
DECT2_AVX2_TARGET LdpcCode::Result LdpcCode::Decoder::decodeFixed(const float* llr, uint8_t* info, int maxIter, float alpha) {
    constexpr int Z = kLdpcZ;
    const int c = code_.c_, e = code_.e_;
    float mag[8] = {};
    for (int i = 0; i < kLdpcSent; i += 8) for (int k = 0; k < 8; k++) mag[k] += std::min(1000.f, std::fabs(llr[i + k]));
    const float sum = mag[0] + mag[1] + mag[2] + mag[3] + mag[4] + mag[5] + mag[6] + mag[7];
    float mean = sum / (float)kLdpcSent;
    // a few bits far stronger than the rest (interference that comes and goes) must not set the scale: the rest would be rounded away. When the
    // others are under a third of the mean, their own mean counts, and the strong ones end at the clip.
    {
        float part[8] = {0}, count[8] = {0};
        const float strong = 3.f * mean;
        for (int i = 0; i < kLdpcSent; i += 8) for (int k = 0; k < 8; k++) {
            const float a = std::fabs(llr[i + k]), in = (a < strong) & (a > 0.f) ? 1.f : 0.f;
            part[k] += in * std::min(a, 1000.f); count[k] += in;
        }
        float p = 0.f, c = 0.f;
        for (int k = 0; k < 8; k++) { p += part[k]; c += count[k]; }
        if (c > 0.f && p > 0.f && 3.f * p < mean * c) mean = p / c;
    }
    const float scale = mean > 0.f ? kMeanQ / mean : 1.f;
    int turn[59] = {};
    for (int col = 0; col < 59; col++) {
        int16_t* u = &lv16_[(size_t)col * kColQ];
        const int skip = col == 0 ? 5 : 0;
        const float* x = llr + col * Z - 5;
        for (int i = 0; i < skip; i++) u[i] = 0;
        for (int i = skip; i < Z; i++) {
            const float v = std::max(-(float)kClipQ, std::min((float)kClipQ, x[i] * scale));
            u[i] = (int16_t)(int)(v + (v < 0.f ? -0.5f : 0.5f));
        }
        std::memcpy(u + Z, u, (size_t)Z * sizeof(int16_t));
        u[2 * Z] = u[0]; u[2 * Z + 1] = 0;
    }
    std::fill(r16_.begin(), r16_.end(), (int16_t)0);
    const int16_t alphaQ15 = (int16_t)std::max(0.f, std::min(32767.f, alpha * 32768.f + 0.5f));
    uint64_t have = 0;
    auto rowSum = [&](int row) {   // the parity checks of a row on the hard decisions (a column is packed when a row first needs it)
        Bits acc;
        for (const Edge& ed : code_.rows_[(size_t)row]) {
            uint64_t* h = &hard_[(size_t)ed.col * 2];
            if (!((have >> ed.col) & 1)) { packSigns(&lv16_[(size_t)ed.col * kColQ], h); h[1] &= kMaskHi; have |= 1ull << ed.col; }
            const int d = ed.shift - turn[ed.col];
            acc = acc ^ rotr(Bits{h[0], h[1]}, d < 0 ? d + Z : d);
        }
        return acc;
    };
    Result res;
    int16_t* cols[59];
    int off[59];
    for (int iter = 1; iter <= maxIter; iter++) {
        for (int row = 0; row < c; row++) {
            const auto& edges = code_.rows_[(size_t)row];
            const int deg = (int)edges.size();
            for (int b = 0; b < deg; b++) {
                const Edge& ed = edges[(size_t)b];
                const int d = ed.shift - turn[ed.col];
                cols[b] = &lv16_[(size_t)ed.col * kColQ];
                off[b] = d < 0 ? d + Z : d;
                turn[ed.col] = ed.shift;
            }
            checkRowQ(cols, off, &r16_[(size_t)code_.edgeBase_[(size_t)row] * 128], q16_.data(), deg, alphaQ15);
        }
        res.iterations = iter;
        have = 0;
        const bool judge = iter == 4 || iter == 12;   // give up early on a word that is plainly not converging, see decodeBody
        int weight = 0;
        bool bad = false;
        for (int row = 0; row < c && (judge || !bad); row++) {
            const Bits a = rowSum(row);
            if (zero(a)) continue;
            bad = true;
            if (judge) weight += std::popcount(a.lo) + std::popcount(a.hi);
        }
        if (!bad) { res.ok = true; break; }
        if (judge && weight > (iter == 4 ? c * Z / 4 : c * Z / 5)) break;
    }
    for (int j = 0; j < e; j++) {
        const int16_t* u = &lv16_[(size_t)(c + j) * kColQ + (size_t)(Z - turn[c + j])];
        for (int i = 0; i < Z; i++) info[j * Z + i] = (uint8_t)(u[i] < 0);
    }
    scaleQ_ = scale;
    return res;
}

// After decodeFixed has failed: whether the word was too much for 16 bits, so that float may still decode it. That is a word whose bits differ
// greatly in reliability, and its values tell it apart from one that is only noisy, for which a second try would be a waste of time:
// - many channel values rounded to almost nothing, because strong bits set the scale: 8 % of those that are neither erased (exactly zero, they
//   lose nothing) nor strong themselves, over three times the mean. (Interference pulses on a strong signal: 7 to 22 % of all; a signal at its
//   threshold and noise: 1 %, with a 0 dB echo 4 to 7.6 %, where float gains next to nothing.)
// - many totals grown to near the clip without the checks being met (a carrier wave on a strong signal: over 1700; else none)
DECT2_AVX2_TARGET bool LdpcCode::Decoder::fixedUnfit(const float* llr) const {
    const float limit = kWeakQ / scaleQ_, strong = 3.f * kMeanQ / scaleQ_;
    int weak = 0, plain = 0;
    for (int i = 0; i < kLdpcSent; i++) { const float a = std::fabs(llr[i]); weak += (a < limit) & (a > 0.f); plain += (a < strong) & (a > 0.f); }
    if (weak > plain * 2 / 25) return true;
    int high = 0;
    for (int col = 0; col < 59; col++) {
        const int16_t* u = &lv16_[(size_t)col * kColQ];
        for (int i = 0; i < kLdpcZ; i++) high += (u[i] >= kClipQ / 2) | (u[i] <= -kClipQ / 2);
    }
    return high > kLdpcSent / 50;
}
#endif

// The decoder body is compiled twice on x86-64 (baseline and AVX2 + FMA, picked at run time, see dect2/dsp/simd.h): the planar 128 lane loops below
// are written to be vectorised by the compiler.
DECT2_SIMD_MEMBER_BODY LdpcCode::Result LdpcCode::Decoder::decodeBody(const float* llr, uint8_t* info, int maxIter, float alpha, bool boxCorr, float clip) {
    const int c = code_.c_, e = code_.e_;
    constexpr int Z = kLdpcZ;
    // The a posteriori values are clipped far above their useful range. A tight clip (40 was tried) breaks the layered update, which subtracts
    // the stored check message from the clipped total: a word that had converged to its information bits could then diverge to the wrong
    // word within a few iterations (about 1 in 1000 words at 3 dB above the threshold).
    const float kClip = clip;
    float* lvAll = lv_.data();
    for (int col = 0; col < 59; col++) {
        float* lv = &lv_[(size_t)col * 128];
        for (int i = 0; i < Z; i++) {
            const int v = col * Z + i;
            lv[i] = v < 5 ? 0.f : std::max(-kClip, std::min(kClip, llr[v - 5]));
        }
        lv[Z] = 0.f;
    }
    Result res;
    // Hard decisions (a column is packed when a check first needs it) and the parity checks: the number of unsatisfied block rows; with
    // stopAtFirst the count stops at the first one (only whether all checks hold matters)
    uint64_t have = 0;
    auto hardOf = [&](int col) {
        if (!((have >> col) & 1)) {
            const float* u = &lvAll[(size_t)col * 128];
            uint64_t w[2] = {0, 0};
            for (int g = 0; g < 16; g++) {
                uint32_t byte = 0;
                for (int k = 0; k < 8; k++) byte |= (uint32_t)(u[g * 8 + k] < 0) << k;
                w[g >> 3] |= (uint64_t)byte << (8 * (g & 7));
            }
            hard_[(size_t)col * 2] = w[0]; hard_[(size_t)col * 2 + 1] = w[1] & kMaskHi;   // bit 127 is the padding slot
            have |= 1ull << col;
        }
        return Bits{hard_[(size_t)col * 2], hard_[(size_t)col * 2 + 1]};
    };
    auto checks = [&](bool stopAtFirst) {
        have = 0;
        int bad = 0;
        for (int row = 0; row < c; row++) {
            Bits acc;
            for (const Edge& ed : code_.rows_[(size_t)row]) acc = acc ^ rotr(hardOf(ed.col), ed.shift);
            if (!zero(acc)) { bad++; if (stopAtFirst) break; }
        }
        return bad;
    };
    float min1[128], min2[128], c1[128];
    uint32_t sg[128];
    static const float zeros[128] = {};
    constexpr float kHuge = std::numeric_limits<float>::max();
    for (int iter = 1; iter <= maxIter; iter++) {
        for (int row = 0; row < c; row++) {
            const auto& edges = code_.rows_[(size_t)row];
            const int deg = (int)edges.size();
            const int eBase = code_.edgeBase_[(size_t)row];
            // The totals of the columns of the row are gathered into q_ in check order (a rotation by the shift of the edge), so that the two
            // passes below run over whole 128 lane rows (lane 127 is padding and stays zero).
            for (int b = 0; b < deg; b++) {
                const float* lv = &lv_[(size_t)edges[(size_t)b].col * 128];
                float* qb = &q_[(size_t)b * 128];
                const int sh = edges[(size_t)b].shift;
                std::memcpy(qb, lv + sh, (size_t)(Z - sh) * sizeof(float));
                std::memcpy(qb + (Z - sh), lv, (size_t)sh * sizeof(float));
                qb[Z] = 0.f;
            }
            // Pass 1: the two smallest magnitudes and the product of the signs of the variable-to-check messages q = total - old check message.
            // (q is computed again in pass 2 instead of being stored: the same subtraction gives the same bits.)
            {
                const float* __restrict qb = &q_[0];
                const float* __restrict ro = iter == 1 ? zeros : &r_[(size_t)eBase * 128];
                for (int i = 0; i < 128; i++) {
                    const float q = qb[i] - ro[i];
                    min1[i] = std::fabs(q); min2[i] = kHuge; sg[i] = std::bit_cast<uint32_t>(q) & 0x80000000u;
                }
            }
            for (int b = 1; b < deg; b++) {
                const float* __restrict qb = &q_[(size_t)b * 128];
                const float* __restrict ro = iter == 1 ? zeros : &r_[(size_t)(eBase + b) * 128];
                for (int i = 0; i < 128; i++) {
                    const float q = qb[i] - ro[i], a = std::fabs(q);
                    min2[i] = std::min(min2[i], std::max(a, min1[i]));
                    min1[i] = std::min(min1[i], a);
                    sg[i] ^= std::bit_cast<uint32_t>(q) & 0x80000000u;
                }
            }
            // the two-minimum correction (dect2/dsp/minsum_corr.h): the edges not holding the smallest input get c1
            if (boxCorr) for (int i = 0; i < 128; i++) c1[i] = boxMin1(min1[i], min2[i]);
            else for (int i = 0; i < 128; i++) c1[i] = min1[i];
            // Pass 2: new check messages (the edge holding the minimum gets the second minimum; with a tie both values are equal) and totals.
            // The messages of the first iteration start from zero (r_ is not cleared), hence the two instances.
            auto pass2 = [&](auto firstIter) {
                for (int b = 0; b < deg; b++) {
                    float* __restrict qb = &q_[(size_t)b * 128];
                    float* __restrict rn = &r_[(size_t)(eBase + b) * 128];
                    for (int i = 0; i < 128; i++) {
                        const float q = qb[i] - (firstIter ? 0.f : rn[i]), a = std::fabs(q);
                        const float m = (a == min1[i] ? min2[i] : c1[i]) * alpha;
                        const uint32_t sign = sg[i] ^ (std::bit_cast<uint32_t>(q) & 0x80000000u);
                        const float v = std::bit_cast<float>(std::bit_cast<uint32_t>(m) | sign);
                        rn[i] = v;
                        qb[i] = q + v;
                    }
                    float* lv = &lv_[(size_t)edges[(size_t)b].col * 128];
                    const int sh = edges[(size_t)b].shift;
                    const int n1 = Z - sh;
                    for (int i = 0; i < n1; i++) lv[i + sh] = std::max(-kClip, std::min(kClip, qb[i]));
                    for (int i = n1; i < Z; i++) lv[i + sh - Z] = std::max(-kClip, std::min(kClip, qb[i]));
                }
            };
            if (iter == 1) pass2(std::true_type{}); else pass2(std::false_type{});
        }
        // hard decisions and the parity checks
        const int badRows = checks(iter != 4 && iter != 12 && iter < 12);
        res.iterations = iter;
        if (badRows == 0) { res.ok = true; break; }
        // Words that are plainly not converging are given up early. The unsatisfied checks (as a share of all c * 127) of the words that go on to
        // decode, measured on a real recording: at most 0.18 after 4 iterations and 0.15 after 12; the words that do not decode are at 0.33 median.
        if (iter == 4 || iter == 12) {
            int weight = 0;
            for (int row = 0; row < c; row++) {
                Bits acc;
                for (const Edge& ed : code_.rows_[(size_t)row]) acc = acc ^ rotr(hardOf(ed.col), ed.shift);
                weight += std::popcount(acc.lo) + std::popcount(acc.hi);
            }
            if (weight > (iter == 4 ? code_.c_ * Z / 4 : code_.c_ * Z / 5)) break;
        }
    }
    for (int j = 0; j < e; j++) {
        const float* lv = &lvAll[(size_t)(c + j) * 128];
        for (int i = 0; i < Z; i++) info[j * Z + i] = (uint8_t)(lv[i] < 0);
    }
    return res;
}

DECT2_AVX2_TARGET LdpcCode::Result LdpcCode::Decoder::decodeAvx2(const float* llr, uint8_t* info, int maxIter, float alpha, bool boxCorr, float clip) { return decodeBody(llr, info, maxIter, alpha, boxCorr, clip); }

LdpcCode::Result LdpcCode::Decoder::decode(const float* llr, uint8_t* info, int maxIter, float alpha, bool boxCorr) {
    Result res;
    res.iterations = 1;
    // mostly erased input
    int zeros = 0;
    for (int i = 0; i < kLdpcSent; i++) zeros += llr[i] == 0.f;
    if (zeros > kLdpcSent / 3) {
        const float* x = llr + code_.c_ * kLdpcZ - 5;
        for (int i = 0; i < code_.infoBits(); i++) info[i] = (uint8_t)(x[i] < 0.f);
        return res;
    }
    if (cleanWord(llr, info)) { res.ok = true; return res; }
    float clip = 1000.f;
#ifdef DTMB_LDPC_FIXED
    if (fixed_ && !boxCorr && hasFixedPoint()) {   // the correction needs the true LLR scale
        res = decodeFixed(llr, info, maxIter, alpha);
        if (res.ok || !secondTry_ || !fixedUnfit(llr)) return res;
        clip *= kMeanQ / scaleQ_;   // a second try, in float: with a clip of 1000 times the mean, as a strong signal reaches 1000 itself
    }
#endif
#ifdef DECT2_X86_DISPATCH
    if (cpuHasAvx2()) return decodeAvx2(llr, info, maxIter, alpha, boxCorr, clip);
#endif
    return decodeBody(llr, info, maxIter, alpha, boxCorr, clip);
}

const LdpcCode& ldpcCode(Rate r) {
    static std::once_flag once;
    static std::unique_ptr<LdpcCode> codes[3];
    std::call_once(once, [] { for (int i = 0; i < 3; i++) codes[i] = std::make_unique<LdpcCode>((Rate)i); });
    return *codes[(int)r];
}

// ---------------------------------------------------------------- BCH
namespace {
constexpr uint32_t kBchPoly = 0x409;   // x^10 + x^3 + 1
// Eight bits at a time: (rem << 8) mod p is a table of 1024 entries, the byte is added to it (the byte has fewer bits than the polynomial).
uint32_t bchRem(const uint8_t* bits, int n, int extraZeros) {
    static const std::array<uint16_t, 1024> shift8 = [] {
        std::array<uint16_t, 1024> t{};
        for (uint32_t r = 0; r < 1024; r++) {
            uint32_t v = r;
            for (int k = 0; k < 8; k++) { v <<= 1; if (v & 0x400u) v ^= kBchPoly; }
            t[r] = (uint16_t)v;
        }
        return t;
    }();
    uint32_t rem = 0;
    int i = 0;
    if constexpr (std::endian::native == std::endian::little) {
        for (; i + 8 <= n; i += 8) {
            uint64_t v;
            std::memcpy(&v, bits + i, 8);   // one bit per byte, the first bit in the lowest byte: gather them into a byte, the first bit on top
            const uint32_t byte = (uint32_t)((v * 0x8040201008040201ull) >> 56);
            rem = shift8[rem] ^ byte;
        }
    }
    for (; i < n + extraZeros; i++) {
        rem = (rem << 1) | (i < n ? bits[i] : 0u);
        if (rem & 0x400u) rem ^= kBchPoly;
    }
    return rem;
}
const std::vector<int16_t>& bchSyndromeTable() {
    static const std::vector<int16_t> t = [] {
        std::vector<int16_t> v(1024, -1);
        std::vector<uint8_t> w((size_t)kBchN, 0);
        for (int p = 0; p < kBchN; p++) {
            std::fill(w.begin(), w.end(), 0);
            w[(size_t)p] = 1;
            v[bchRem(w.data(), kBchN, 0)] = (int16_t)p;
        }
        return v;
    }();
    return t;
}
} // namespace

void bchEncode(const uint8_t* msg, uint8_t* word) {
    std::memcpy(word, msg, kBchK);
    const uint32_t rem = bchRem(msg, kBchK, 10);
    for (int i = 0; i < 10; i++) word[kBchK + i] = (uint8_t)((rem >> (9 - i)) & 1);
}

int bchDecode(uint8_t* word) {
    const uint32_t syn = bchRem(word, kBchN, 0);
    if (syn == 0) return 0;
    const int p = bchSyndromeTable()[syn];
    if (p < 0) return -1;
    word[p] ^= 1;
    return 1;
}

// ---------------------------------------------------------------- 4QAM-NR
void nrSoftDecode(const float* l, float* out) {
    static const std::array<uint8_t, 256> par = [] {
        std::array<uint8_t, 256> t{};
        for (int v = 0; v < 256; v++) t[(size_t)v] = nrParity((uint8_t)v);
        return t;
    }();
    // the cost of a candidate is the sum of the LLRs at its one bits: tables of 16 per nibble of the byte and of its parity byte
    float a_lo[16], a_hi[16], b_lo[16], b_hi[16];
    a_lo[0] = a_hi[0] = b_lo[0] = b_hi[0] = 0.f;
    for (int v = 1; v < 16; v++) {
        const int bit = std::countr_zero((unsigned)v), prev = v & (v - 1);
        a_lo[v] = a_lo[prev] + l[7 - bit];
        a_hi[v] = a_hi[prev] + l[7 - (bit + 4)];
        b_lo[v] = b_lo[prev] + l[15 - bit];
        b_hi[v] = b_hi[prev] + l[15 - (bit + 4)];
    }
    float cost[256];
    for (int h = 0; h < 16; h++) for (int j = 0; j < 16; j++) {
        const int v = h * 16 + j, y = par[(size_t)v];
        cost[v] = a_hi[h] + a_lo[j] + b_hi[y >> 4] + b_lo[y & 15];
    }
    // minima over the words with each bit clear and set: reduce the high nibble away to rows of 16, then the low nibble to 16 values
    float rowMin[16], colMin[16];
    for (int j = 0; j < 16; j++) rowMin[j] = cost[j];
    for (int h = 1; h < 16; h++) for (int j = 0; j < 16; j++) rowMin[j] = std::min(rowMin[j], cost[h * 16 + j]);
    for (int h = 0; h < 16; h++) {
        float m = cost[h * 16];
        for (int j = 1; j < 16; j++) m = std::min(m, cost[h * 16 + j]);
        colMin[h] = m;
    }
    for (int bit = 0; bit < 8; bit++) {   // bit of the byte; out[7 - bit]
        const float* src = bit < 4 ? rowMin : colMin;
        const int sh = bit < 4 ? bit : bit - 4;
        float m0 = std::numeric_limits<float>::max(), m1 = m0;
        for (int v = 0; v < 16; v++) { if ((v >> sh) & 1) m1 = std::min(m1, src[v]); else m0 = std::min(m0, src[v]); }
        out[7 - bit] = m1 - m0;
    }
}

} // namespace dect2::dtmb
