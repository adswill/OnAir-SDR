// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The two short Reed-Solomon codes of the railway data radios: 12 symbols and 4 check symbols, two errors corrected (ATCS over GF(32), PTC over GF(256)).
#pragma once
#include <array>
#include <cstdint>

namespace dect2::rail {

// Symbols of Bits bits, the field's polynomial, and the power of the first of the four roots in a row
template <int Bits, unsigned Poly, int First> class ShortRs {
    static constexpr int kOrder = (1 << Bits) - 1;
    struct Tables { std::array<uint8_t, 2 * kOrder> exp{}; std::array<int, kOrder + 1> log{}; };
    static constexpr Tables make() {
        Tables t;
        unsigned v = 1;
        for (int i = 0; i < kOrder; i++) {
            t.exp[(size_t)i] = t.exp[(size_t)(i + kOrder)] = (uint8_t)v;
            t.log[v] = i;
            v <<= 1;
            if (v & (1u << Bits)) v ^= Poly;
        }
        return t;
    }
    static constexpr Tables kT = make();

public:
    static constexpr unsigned mul(unsigned a, unsigned b) { return a && b ? kT.exp[(size_t)(kT.log[a] + kT.log[b])] : 0; }
    static constexpr unsigned div(unsigned a, unsigned b) { return a ? kT.exp[(size_t)(kT.log[a] + kOrder - kT.log[b])] : 0; }
    static constexpr unsigned power(int e) { return kT.exp[(size_t)(((e % kOrder) + kOrder) % kOrder)]; }

    // code[0] goes with the highest power. Corrects in place and returns how many symbols were wrong, -1 when there are too many.
    static int correct(uint8_t* code, int n) {
        unsigned s[4];
        for (int i = 0; i < 4; i++) {
            s[i] = 0;
            for (int k = 0; k < n; k++) s[i] = mul(s[i], power(First + i)) ^ code[k];
        }
        if (!(s[0] | s[1] | s[2] | s[3])) return 0;
        const auto fix = [&](int p, unsigned y) { code[n - 1 - p] = (uint8_t)(code[n - 1 - p] ^ div(y, power(First * p))); };
        const unsigned det = mul(s[1], s[1]) ^ mul(s[0], s[2]);
        if (!det) {   // one error, or none that can be told
            if (!s[0] || !s[1] || mul(s[2], s[2]) != mul(s[1], s[3])) return -1;
            const int p = kT.log[div(s[1], s[0])];
            if (p >= n) return -1;
            fix(p, s[0]);
            return 1;
        }
        const unsigned a = div(mul(s[1], s[2]) ^ mul(s[0], s[3]), det), b = div(mul(s[1], s[3]) ^ mul(s[2], s[2]), det);
        int at[2], found = 0;
        for (int p = 0; p < n && found < 2; p++) {
            const unsigned x = power(p);
            if ((mul(x, x) ^ mul(a, x) ^ b) == 0) at[found++] = p;
        }
        if (found < 2) return -1;
        const unsigned x0 = power(at[0]), x1 = power(at[1]);
        const unsigned y1 = div(s[1] ^ mul(s[0], x0), x0 ^ x1);
        fix(at[0], s[0] ^ y1);
        fix(at[1], y1);
        return 2;
    }
};

} // namespace dect2::rail
