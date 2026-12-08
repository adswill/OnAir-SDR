// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The K=7 rate 1/2 convolutional code of CCSDS 131.0-B and its relatives: encoder, block Viterbi decoder and a continuous one.
// Generators 0x4F and 0x6D with the newest bit in the register's LSB; a code "kind" says which comes first and whether one is inverted.
// Soft symbols: positive = 1.
#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2::cubesat::k7 {

// kind: 0 = 0x4F, inverted 0x6D (CCSDS); 1 = inverted 0x6D, 0x4F (NASA-DSN); 2 = 0x4F, 0x6D; 3 = 0x6D, 0x4F
inline int parity7(unsigned v) { v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return (int)(v & 1u); }
inline int symbols(int kind, unsigned reg) {          // bit 1 = first symbol, bit 0 = second
    const int a = parity7(reg & 0x4Fu), b = parity7(reg & 0x6Du);
    switch (kind) {
    case 1: return ((b ^ 1) << 1) | a;
    case 2: return (a << 1) | b;
    case 3: return (b << 1) | a;
    default: return (a << 1) | (b ^ 1);
    }
}

// path metrics of the 64 states (state = the last six input bits), one step per symbol pair
class Trellis {
public:
    void reset(int kind) {
        for (unsigned r = 0; r < 128; r++) out_[r] = (uint8_t)symbols(kind, r);
        metric_.fill(-1e30f);
        metric_[0] = 0.f;
    }
    // returns the survivor decisions: bit s set = state s came from the predecessor with its top bit set
    uint64_t step(float a, float b) {
        const float branch[4] = {-a - b, -a + b, a - b, a + b};
        std::array<float, 64> next;
        uint64_t dec = 0;
        float top = -1e30f;
        for (unsigned s = 0; s < 64; s++) {
            const unsigned p0 = s >> 1, p1 = p0 | 32u;
            const float m0 = metric_[p0] + branch[out_[(p0 << 1) | (s & 1u)]];
            const float m1 = metric_[p1] + branch[out_[(p1 << 1) | (s & 1u)]];
            if (m1 > m0) { next[s] = m1; dec |= (uint64_t)1 << s; } else next[s] = m0;
            top = std::max(top, next[s]);
        }
        for (float& m : next) m = std::max(m - top, -1e30f);
        metric_ = next;
        return dec;
    }
    unsigned best() const { return (unsigned)(std::max_element(metric_.begin(), metric_.end()) - metric_.begin()); }
    bool reached(unsigned s) const { return metric_[s] > -1e29f; }

private:
    std::array<float, 64> metric_{};
    std::array<uint8_t, 128> out_{};
};

inline unsigned previous(unsigned state, uint64_t dec) { return (state >> 1) | (unsigned)(((dec >> state) & 1u) << 5); }

// n symbols give n/2 bits (one per element); the path starts in state 0 and, when terminated, ends there
inline bool decode(const float* soft, size_t n, int kind, bool terminated, std::vector<uint8_t>& bits) {
    const size_t steps = n / 2;
    bits.clear();
    if (!soft || !steps) return false;
    Trellis t;
    t.reset(kind);
    std::vector<uint64_t> dec(steps);
    for (size_t i = 0; i < steps; i++) dec[i] = t.step(soft[2 * i], soft[2 * i + 1]);
    unsigned s = terminated ? 0u : t.best();
    if (!t.reached(s)) return false;
    bits.resize(steps);
    for (size_t i = steps; i-- > 0;) { bits[i] = (uint8_t)(s & 1u); s = previous(s, dec[i]); }
    return true;
}

} // namespace dect2::cubesat::k7
