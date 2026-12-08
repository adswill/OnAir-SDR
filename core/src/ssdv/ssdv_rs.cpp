// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "ssdv_rs.h"
#include <array>
#include <cstring>

namespace dect2 {
namespace ssdv {
namespace {

struct Field {
    uint8_t exp[510];
    int log[256] = {};
    std::array<uint8_t, kRsParity + 1> gen{};   // generator polynomial, gen[0] is the leading 1
    Field() {
        int x = 1;
        for (int i = 0; i < 255; i++) {
            exp[i] = exp[i + 255] = (uint8_t)x;
            log[x] = i;
            x <<= 1;
            if (x & 0x100) x ^= 0x187;
        }
        gen[0] = 1;
        for (int j = 0; j < kRsParity; j++) {
            const uint8_t r = beta(112 + j);
            for (int i = j + 1; i > 0; i--) gen[i] ^= mul(gen[i - 1], r);
        }
    }
    uint8_t mul(uint8_t a, uint8_t b) const { return a && b ? exp[log[a] + log[b]] : 0; }
    uint8_t div(uint8_t a, uint8_t b) const { return a ? exp[log[a] + 255 - log[b]] : 0; }   // b != 0
    uint8_t beta(int n) const { return exp[(((n % 255) + 255) % 255) * 11 % 255]; }         // (a^11)^n
};
const Field& field() { static const Field f; return f; }

// lowest power first
uint8_t evaluate(const uint8_t* p, int n, uint8_t x) {
    const Field& f = field();
    uint8_t v = 0;
    for (int i = n - 1; i >= 0; i--) v = (uint8_t)(f.mul(v, x) ^ p[i]);
    return v;
}

} // namespace

void rsParity(const uint8_t* data, uint8_t* parity) {
    const Field& f = field();
    std::memset(parity, 0, kRsParity);
    for (int i = 0; i < kRsData; i++) {
        const uint8_t fb = (uint8_t)(data[i] ^ parity[0]);
        std::memmove(parity, parity + 1, kRsParity - 1);
        parity[kRsParity - 1] = 0;
        for (int k = 0; k < kRsParity; k++) parity[k] ^= f.mul(fb, f.gen[k + 1]);
    }
}

int rsCorrect(uint8_t* block) {
    const Field& f = field();
    uint8_t s[kRsParity];
    bool clean = true;
    for (int j = 0; j < kRsParity; j++) {
        const uint8_t r = f.beta(112 + j);
        uint8_t v = 0;
        for (int i = 0; i < kRsBlock; i++) v = (uint8_t)(f.mul(v, r) ^ block[i]);
        s[j] = v;
        if (v) clean = false;
    }
    if (clean) return 0;
    // Berlekamp-Massey: the error locator
    uint8_t loc[kRsParity + 1] = {1}, prev[kRsParity + 1] = {1}, last = 1;
    int len = 0, shift = 1;
    for (int n = 0; n < kRsParity; n++, shift++) {
        uint8_t d = s[n];
        for (int i = 1; i <= len; i++) d ^= f.mul(loc[i], s[n - i]);
        if (!d) continue;
        uint8_t old[kRsParity + 1];
        std::memcpy(old, loc, sizeof loc);
        const uint8_t scale = f.div(d, last);
        for (int i = 0; i + shift <= kRsParity; i++) loc[i + shift] ^= f.mul(scale, prev[i]);
        if (2 * len <= n) {
            len = n + 1 - len;
            std::memcpy(prev, old, sizeof old);
            last = d;
            shift = 0;
        }
    }
    if (len > kRsParity / 2) return -1;
    uint8_t omega[kRsParity] = {};   // syndromes times locator, mod x^32
    for (int i = 0; i < kRsParity; i++)
        for (int k = 0; k <= len && k <= i; k++) omega[i] ^= f.mul(loc[k], s[i - k]);
    uint8_t deriv[kRsParity / 2] = {};
    for (int i = 1; i <= len; i += 2) deriv[i - 1] = loc[i];
    // Chien search and Forney
    uint8_t fixed[kRsBlock];
    std::memcpy(fixed, block, kRsBlock);
    int found = 0;
    for (int i = 0; i < kRsBlock; i++) {
        const int power = kRsBlock - 1 - i;
        const uint8_t inv = f.beta(-power);
        if (evaluate(loc, len + 1, inv)) continue;
        const uint8_t den = evaluate(deriv, kRsParity / 2, inv);
        if (!den) return -1;
        fixed[i] ^= f.mul(f.beta(power * (1 - 112)), f.div(evaluate(omega, kRsParity, inv), den));
        found++;
    }
    if (found != len) return -1;
    std::memcpy(block, fixed, kRsBlock);
    return found;
}

} // namespace ssdv
} // namespace dect2
