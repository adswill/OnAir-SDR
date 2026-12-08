// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test side definitions, independent of the library's coders: GF(2^8) with x^8+x^7+x^2+x+1, Reed-Solomon syndromes (roots
// alpha^(11*(112+i))) and the CCSDS pseudo random sequence as a bit recurrence of x^8+x^7+x^5+x^3+1.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace rscheck {

inline uint8_t mul(uint8_t a, uint8_t b) {
    unsigned r = 0, x = a;
    for (int i = 0; i < 8; i++) {
        if (b & (1u << i)) r ^= x;
        x <<= 1;
        if (x & 0x100u) x ^= 0x187u;
    }
    return (uint8_t)r;
}

inline bool syndromesZero(const std::vector<uint8_t>& word, int nroots) {
    for (int i = 0; i < nroots; i++) {
        uint8_t root = 1;
        for (int k = 0; k < (11 * (112 + i)) % 255; k++) root = mul(root, 2);
        uint8_t s = 0;
        for (uint8_t c : word) s = (uint8_t)(mul(s, root) ^ c);
        if (s) return false;
    }
    return true;
}

inline std::vector<uint8_t> pnSequence(size_t bytes) {
    std::vector<int> a(bytes * 8 + 8, 1);
    for (size_t n = 8; n < a.size(); n++) a[n] = a[n - 1] ^ a[n - 3] ^ a[n - 5] ^ a[n - 8];
    std::vector<uint8_t> out(bytes);
    for (size_t i = 0; i < bytes * 8; i++) out[i / 8] |= (uint8_t)(a[i] << (7 - i % 8));
    return out;
}

} // namespace rscheck
