// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See viterbi27_block.h.
#include "dect2/dsp/viterbi27_block.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/viterbi27_step.h"
#include <algorithm>
#include <cstring>
#if defined(DECT2_X86_DISPATCH)
#include <immintrin.h>
#elif defined(__x86_64__)
#include <emmintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && (defined(__clang__) || __GNUC__ >= 12)
#define DECT2_BYTE_VECTORS 1   // the compiler's own vectors, with the shuffles
#endif

namespace dect2::dsp {

// A metric is a cost: the sum of the soft values that contradict the path, less the cost of the best path (taken off every eighth step), in a
// byte that stays at 255. Even noise adds less than 100 to the best path in eight steps, and a state 150 behind is out of the race.
// The two ways into a butterfly's states cost c and |a| + |b| - c.
namespace {

struct Costs {
    alignas(32) uint8_t which[32], other[32];   // for butterfly j the byte of the four costs below: bit 0 set, the first code bit is a 0; bit 1, the second
    Costs() {
        const vit27::Signs& s = vit27::signs();
        for (int j = 0; j < 32; j++) { which[j] = (uint8_t)((s.a[j] < 0) | (s.b[j] < 0) << 1); other[j] = which[j] ^ 3; }
    }
};
const Costs& costs() { static const Costs c; return c; }

// The costs of the code bits 11, 01, 10 and 00 in the four bytes of w[i], for `steps` pairs
void stepCosts(const int8_t* soft, int steps, uint32_t* w) {
    typedef uint16_t U8 __attribute__((vector_size(16)));
    typedef int8_t S16 __attribute__((vector_size(16)));
    int i = 0;
#if defined(DECT2_BYTE_VECTORS)
    for (; i + 8 <= steps; i += 8) {
        S16 x;
        std::memcpy(&x, soft + 2 * i, 16);
        const S16 less = x < 0;
        const U8 p = (U8)(x & ~less), n = (U8)(-x & less);          // what a 0 and a 1 have against them, for the two code bits
        const U8 a = (n & 255) | (p << 8), nb = n >> 8, pb = p >> 8;
        const U8 lo = a + (nb | nb << 8), hi = a + (pb | pb << 8);
        const U8 z0 = __builtin_shufflevector(lo, hi, 0, 8, 1, 9, 2, 10, 3, 11), z1 = __builtin_shufflevector(lo, hi, 4, 12, 5, 13, 6, 14, 7, 15);
        std::memcpy(w + i, &z0, 16); std::memcpy(w + i + 4, &z1, 16);
    }
#endif
    for (; i < steps; i++) {
        const int a = soft[2 * i], b = soft[2 * i + 1];
        const uint32_t pa = (uint32_t)std::max(a, 0), na = (uint32_t)std::max(-a, 0), pb = (uint32_t)std::max(b, 0), nb = (uint32_t)std::max(-b, 0);
        w[i] = (na + nb) | (pa + nb) << 8 | (na + pb) << 16 | (pa + pb) << 24;
    }
}

#if defined(DECT2_X86_DISPATCH)
DECT2_AVX2_TARGET void acsAvx2(uint8_t* metric, const uint32_t* w, int steps, uint64_t* dec) {
    const __m256i which = _mm256_load_si256((const __m256i*)costs().which), other = _mm256_load_si256((const __m256i*)costs().other);
    __m256i lo = _mm256_loadu_si256((const __m256i*)metric), hi = _mm256_loadu_si256((const __m256i*)(metric + 32));
    for (int i = 0; i < steps; i++) {
        const __m256i four = _mm256_set1_epi32((int)w[i]), c = _mm256_shuffle_epi8(four, which), d = _mm256_shuffle_epi8(four, other);
        const __m256i p0 = _mm256_adds_epu8(lo, c), p1 = _mm256_adds_epu8(hi, d), q0 = _mm256_adds_epu8(lo, d), q1 = _mm256_adds_epu8(hi, c);
        const __m256i e = _mm256_min_epu8(p0, p1), o = _mm256_min_epu8(q0, q1), ke = _mm256_cmpeq_epi8(e, p0), ko = _mm256_cmpeq_epi8(o, q0);   // k: the lower way stays
        const uint32_t l = (uint32_t)_mm256_movemask_epi8(_mm256_unpacklo_epi8(ke, ko)), h = (uint32_t)_mm256_movemask_epi8(_mm256_unpackhi_epi8(ke, ko));
        dec[i] = ~((uint64_t)((l & 0xFFFF) | h << 16) | (uint64_t)(l >> 16 | (h & 0xFFFF0000u)) << 32);
        const __m256i x = _mm256_unpacklo_epi8(e, o), y = _mm256_unpackhi_epi8(e, o);
        lo = _mm256_permute2x128_si256(x, y, 0x20); hi = _mm256_permute2x128_si256(x, y, 0x31);
        if ((i & 7) == 7 || i + 1 == steps) {
            const __m256i m = _mm256_min_epu8(lo, hi);
            __m128i n = _mm_min_epu8(_mm256_castsi256_si128(m), _mm256_extracti128_si256(m, 1));
            n = _mm_minpos_epu16(_mm_min_epu8(n, _mm_srli_epi16(n, 8)));
            const __m256i best = _mm256_broadcastb_epi8(n);
            lo = _mm256_subs_epu8(lo, best); hi = _mm256_subs_epu8(hi, best);
        }
    }
    _mm256_storeu_si256((__m256i*)metric, lo); _mm256_storeu_si256((__m256i*)(metric + 32), hi);
}
#endif

#if defined(__x86_64__)
void acsBase(uint8_t* metric, const uint32_t* w, int steps, uint64_t* dec) {
    const __m128i which = _mm_load_si128((const __m128i*)costs().which);   // butterflies 16 .. 31: the same with the second code bit turned
    const __m128i one = _mm_set1_epi8(1), two = _mm_set1_epi8(2), ma = _mm_cmpeq_epi8(_mm_and_si128(which, one), one), mb = _mm_cmpeq_epi8(_mm_and_si128(which, two), two);
    __m128i m0 = _mm_loadu_si128((const __m128i*)metric), m1 = _mm_loadu_si128((const __m128i*)(metric + 16));
    __m128i m2 = _mm_loadu_si128((const __m128i*)(metric + 32)), m3 = _mm_loadu_si128((const __m128i*)(metric + 48));
    for (int i = 0; i < steps; i++) {
        __m128i v = _mm_cvtsi32_si128((int)w[i]);
        v = _mm_unpacklo_epi8(v, v); v = _mm_unpacklo_epi16(v, v);
        const __m128i w0 = _mm_shuffle_epi32(v, 0x00), w1 = _mm_shuffle_epi32(v, 0x55), w2 = _mm_shuffle_epi32(v, 0xAA), w3 = _mm_shuffle_epi32(v, 0xFF);
        const __m128i t0 = _mm_xor_si128(w0, _mm_and_si128(ma, _mm_xor_si128(w0, w1))), t1 = _mm_xor_si128(w2, _mm_and_si128(ma, _mm_xor_si128(w2, w3)));
        const __m128i t = _mm_xor_si128(t0, t1), c0 = _mm_xor_si128(t0, _mm_and_si128(mb, t)), c1 = _mm_xor_si128(c0, t);
        const __m128i all = _mm_add_epi8(w0, w3), d0 = _mm_sub_epi8(all, c0), d1 = _mm_sub_epi8(all, c1);
        const __m128i p0 = _mm_adds_epu8(m0, c0), q0 = _mm_adds_epu8(m0, d0), r0 = _mm_adds_epu8(m1, c1), s0 = _mm_adds_epu8(m1, d1);
        const __m128i e0 = _mm_min_epu8(p0, _mm_adds_epu8(m2, d0)), o0 = _mm_min_epu8(q0, _mm_adds_epu8(m2, c0));
        const __m128i e1 = _mm_min_epu8(r0, _mm_adds_epu8(m3, d1)), o1 = _mm_min_epu8(s0, _mm_adds_epu8(m3, c1));
        const __m128i ke0 = _mm_cmpeq_epi8(e0, p0), ko0 = _mm_cmpeq_epi8(o0, q0), ke1 = _mm_cmpeq_epi8(e1, r0), ko1 = _mm_cmpeq_epi8(o1, s0);
        const uint32_t a = (uint32_t)_mm_movemask_epi8(_mm_unpacklo_epi8(ke0, ko0)) | (uint32_t)_mm_movemask_epi8(_mm_unpackhi_epi8(ke0, ko0)) << 16;
        const uint32_t b = (uint32_t)_mm_movemask_epi8(_mm_unpacklo_epi8(ke1, ko1)) | (uint32_t)_mm_movemask_epi8(_mm_unpackhi_epi8(ke1, ko1)) << 16;
        dec[i] = ~(a | (uint64_t)b << 32);
        m0 = _mm_unpacklo_epi8(e0, o0); m1 = _mm_unpackhi_epi8(e0, o0); m2 = _mm_unpacklo_epi8(e1, o1); m3 = _mm_unpackhi_epi8(e1, o1);
        if ((i & 7) == 7 || i + 1 == steps) {
            __m128i n = _mm_min_epu8(_mm_min_epu8(m0, m1), _mm_min_epu8(m2, m3));
            n = _mm_min_epu8(n, _mm_srli_si128(n, 8)); n = _mm_min_epu8(n, _mm_srli_si128(n, 4));
            n = _mm_min_epu8(n, _mm_srli_si128(n, 2)); n = _mm_min_epu8(n, _mm_srli_si128(n, 1));
            n = _mm_unpacklo_epi8(n, n); n = _mm_shuffle_epi32(_mm_shufflelo_epi16(n, 0), 0);
            m0 = _mm_subs_epu8(m0, n); m1 = _mm_subs_epu8(m1, n); m2 = _mm_subs_epu8(m2, n); m3 = _mm_subs_epu8(m3, n);
        }
    }
    _mm_storeu_si128((__m128i*)metric, m0); _mm_storeu_si128((__m128i*)(metric + 16), m1);
    _mm_storeu_si128((__m128i*)(metric + 32), m2); _mm_storeu_si128((__m128i*)(metric + 48), m3);
}
#elif defined(__aarch64__)
void acsBase(uint8_t* metric, const uint32_t* w, int steps, uint64_t* dec) {
    static const uint8_t kPlace[16] = {3, 12, 48, 192, 3, 12, 48, 192, 3, 12, 48, 192, 3, 12, 48, 192};
    const uint8x16_t place = vld1q_u8(kPlace), even = vdupq_n_u8(0x55);   // a butterfly's two decisions side by side, four butterflies to a byte
    const uint8x16_t which0 = vld1q_u8(costs().which), which1 = vld1q_u8(costs().which + 16), other0 = vld1q_u8(costs().other), other1 = vld1q_u8(costs().other + 16);
    uint8x16_t m0 = vld1q_u8(metric), m1 = vld1q_u8(metric + 16), m2 = vld1q_u8(metric + 32), m3 = vld1q_u8(metric + 48);
    for (int i = 0; i < steps; i++) {
        const uint8x16_t four = vreinterpretq_u8_u32(vld1q_dup_u32(w + i));
        const uint8x16_t c0 = vqtbl1q_u8(four, which0), c1 = vqtbl1q_u8(four, which1), d0 = vqtbl1q_u8(four, other0), d1 = vqtbl1q_u8(four, other1);
        const uint8x16_t p0 = vqaddq_u8(m0, c0), p1 = vqaddq_u8(m2, d0), q0 = vqaddq_u8(m0, d0), q1 = vqaddq_u8(m2, c0);
        const uint8x16_t r0 = vqaddq_u8(m1, c1), r1 = vqaddq_u8(m3, d1), s0 = vqaddq_u8(m1, d1), s1 = vqaddq_u8(m3, c1);
        const uint8x16_t e0 = vminq_u8(p0, p1), o0 = vminq_u8(q0, q1), e1 = vminq_u8(r0, r1), o1 = vminq_u8(s0, s1);
        const uint8x16_t ue0 = vcgtq_u8(p0, p1), uo0 = vcgtq_u8(q0, q1), ue1 = vcgtq_u8(r0, r1), uo1 = vcgtq_u8(s0, s1);   // the upper way wins
        const uint8x16_t b = vpaddq_u8(vandq_u8(vbslq_u8(even, ue0, uo0), place), vandq_u8(vbslq_u8(even, ue1, uo1), place));
        vst1_u8(reinterpret_cast<uint8_t*>(dec + i), vget_low_u8(vpaddq_u8(b, b)));
        m0 = vzip1q_u8(e0, o0); m1 = vzip2q_u8(e0, o0); m2 = vzip1q_u8(e1, o1); m3 = vzip2q_u8(e1, o1);
        if ((i & 7) == 7 || i + 1 == steps) {
            const uint8x16_t n = vdupq_n_u8(vminvq_u8(vminq_u8(vminq_u8(m0, m1), vminq_u8(m2, m3))));
            m0 = vqsubq_u8(m0, n); m1 = vqsubq_u8(m1, n); m2 = vqsubq_u8(m2, n); m3 = vqsubq_u8(m3, n);
        }
    }
    vst1q_u8(metric, m0); vst1q_u8(metric + 16, m1); vst1q_u8(metric + 32, m2); vst1q_u8(metric + 48, m3);
}
#elif defined(DECT2_BYTE_VECTORS)
// The same in the compiler's vectors: WebAssembly
typedef uint8_t B16 __attribute__((vector_size(16)));
inline B16 pick(B16 mask, B16 yes, B16 no) { return (mask & yes) | (~mask & no); }
inline B16 addSat(B16 a, B16 b) { const B16 t = a + b; return t | (B16)(t < a); }
inline uint64_t firstBits(const B16& v) {   // of 16 bytes, the first one lowest
    uint64_t x[2];
    std::memcpy(x, &v, 16);
    return (x[0] & 0x0101010101010101ull) * 0x0102040810204080ull >> 56 | ((x[1] & 0x0101010101010101ull) * 0x0102040810204080ull >> 56) << 8;
}
void acsBase(uint8_t* metric, const uint32_t* w, int steps, uint64_t* dec) {
    B16 ma[2], mb[2], m[4];
    for (int j = 0; j < 32; j++) { ma[j / 16][j % 16] = costs().which[j] & 1 ? 255 : 0; mb[j / 16][j % 16] = costs().which[j] & 2 ? 255 : 0; }
    std::memcpy(m, metric, 64);
    for (int i = 0; i < steps; i++) {
        const B16 zero = {}, w0 = zero + (uint8_t)w[i], w1 = zero + (uint8_t)(w[i] >> 8), w2 = zero + (uint8_t)(w[i] >> 16), w3 = zero + (uint8_t)(w[i] >> 24);
        const B16 all = w0 + w3;
        B16 to[4];
        uint64_t won = 0;
        for (int g = 0; g < 2; g++) {
            const B16 c = pick(mb[g], pick(ma[g], w3, w2), pick(ma[g], w1, w0)), d = all - c;
            const B16 p0 = addSat(m[g], c), p1 = addSat(m[g + 2], d), q0 = addSat(m[g], d), q1 = addSat(m[g + 2], c);
            const B16 up = (B16)(p1 < p0), uq = (B16)(q1 < q0), e = pick(up, p1, p0), o = pick(uq, q1, q0);
            to[2 * g] = __builtin_shufflevector(e, o, 0, 16, 1, 17, 2, 18, 3, 19, 4, 20, 5, 21, 6, 22, 7, 23);
            to[2 * g + 1] = __builtin_shufflevector(e, o, 8, 24, 9, 25, 10, 26, 11, 27, 12, 28, 13, 29, 14, 30, 15, 31);
            won |= (firstBits(__builtin_shufflevector(up, uq, 0, 16, 1, 17, 2, 18, 3, 19, 4, 20, 5, 21, 6, 22, 7, 23))
                | firstBits(__builtin_shufflevector(up, uq, 8, 24, 9, 25, 10, 26, 11, 27, 12, 28, 13, 29, 14, 30, 15, 31)) << 16) << (32 * g);
        }
        dec[i] = won;
        std::memcpy(m, to, 64);
        if ((i & 7) == 7 || i + 1 == steps) {
            uint8_t v[64];
            std::memcpy(v, m, 64);
            const uint8_t best = *std::min_element(v, v + 64);
            for (auto& x : m) x -= best;   // no metric is below the best one
        }
    }
    std::memcpy(metric, m, 64);
}
#else
void acsBase(uint8_t* metric, const uint32_t* w, int steps, uint64_t* dec) {
    for (int i = 0; i < steps; i++) {
        uint8_t next[64];
        uint64_t won = 0;
        for (int j = 0; j < 32; j++) {
            const int c = (int)(w[i] >> (8 * costs().which[j]) & 255), d = (int)(w[i] >> (8 * costs().other[j]) & 255);
            const int p0 = std::min(metric[j] + c, 255), p1 = std::min(metric[j + 32] + d, 255), q0 = std::min(metric[j] + d, 255), q1 = std::min(metric[j + 32] + c, 255);
            next[2 * j] = (uint8_t)std::min(p0, p1); next[2 * j + 1] = (uint8_t)std::min(q0, q1);
            won |= (uint64_t)(p1 < p0) << (2 * j) | (uint64_t)(q1 < q0) << (2 * j + 1);
        }
        dec[i] = won;
        const bool level = (i & 7) == 7 || i + 1 == steps;
        const uint8_t best = level ? *std::min_element(next, next + 64) : (uint8_t)0;
        for (int s = 0; s < 64; s++) metric[s] = (uint8_t)(next[s] - best);
    }
}
#endif

} // namespace

void BlockViterbi27::reset() { std::fill(std::begin(m_), std::end(m_), (uint8_t)0); at_ = n_ = traced_ = 0; }

// The states of the best path into path_, from the newest step back to where it meets the last one: from there on the two are the same
void BlockViterbi27::back() {
    unsigned s = 0;
    while (m_[s] != 0) s++;   // the best one has just been taken off
    uint8_t* path = path_ + at_;
    const uint64_t* dec = dec_ + at_;
    int t = n_ - 1;
    const auto step = [&] { path[t] = (uint8_t)s; s = s >> 1 | ((unsigned)(dec[t] >> s) & 1u) << 5; t--; };
    while (t >= traced_) step();
    while (t >= 0 && path[t] != s) step();
}

void BlockViterbi27::push(const int8_t* soft, size_t pairs, std::vector<uint64_t>& out) {
    while (pairs > 0) {
        if (at_ + kSteps > kRoom) {
            std::memmove(path_, path_ + at_, (size_t)n_);
            std::memmove(dec_, dec_ + at_, (size_t)n_ * sizeof dec_[0]);
            at_ = 0;
        }
        const int k = (int)std::min<size_t>(pairs, (size_t)(kSteps - n_));
        uint32_t w[kSteps];
        stepCosts(soft, k, w);
#if defined(DECT2_X86_DISPATCH)
        if (cpuHasAvx2()) acsAvx2(m_, w, k, dec_ + at_ + n_); else
#endif
        acsBase(m_, w, k, dec_ + at_ + n_);
        n_ += k; soft += 2 * k; pairs -= (size_t)k;
        if (n_ < kSteps) return;
        back();
        uint64_t bits = 0;
        for (int t = 0; t < kEmit; t += 8) {   // the low bits of eight bytes, the first one on top
            uint64_t x = 0;
            for (int k = 0; k < 8; k++) x |= (uint64_t)path_[at_ + t + k] << (8 * k);
            bits = bits << 8 | (x & 0x0101010101010101ull) * 0x8040201008040201ull >> 56;
        }
        out.push_back(bits);
        n_ = traced_ = kDepth;
        at_ += kEmit;
    }
}

void BlockViterbi27::flush(std::vector<uint8_t>& bits) {
    if (n_ == 0) return;
    back();
    for (int t = 0; t < n_; t++) bits.push_back((uint8_t)(path_[at_ + t] & 1));
    at_ = n_ = traced_ = 0;
}

} // namespace dect2::dsp
