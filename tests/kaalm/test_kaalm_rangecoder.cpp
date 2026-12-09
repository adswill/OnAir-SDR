// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M range coder: round trips (adaptive symbols + raw bits, many lengths, truncated tails read as zeros) and efficiency.
#include "dect2/kaalm/music_codec.h"

#include <cmath>
#include <cstdio>

using namespace dect2::kaalm;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
static unsigned rs = 12345;
static unsigned rnd() { rs = rs * 1664525u + 1013904223u; return rs >> 8; }

int main() {
    for (int trial = 0; trial < 300; trial++) {
        const int n = trial < 20 ? trial : 1 + (int)(rnd() % 3000);
        std::vector<int> sym(n), bits(n), nb(n);
        RangeEncoder e;
        AdaptiveModel m(16, 0.3), m2(5, 0.5, 2);
        for (int i = 0; i < n; i++) {
            const unsigned u = rnd() % 100;
            sym[i] = u < 60 ? 0 : u < 85 ? 1 : (int)(rnd() % 16);
            nb[i] = 1 + (int)(rnd() % 12);
            bits[i] = (int)(rnd() & ((1u << nb[i]) - 1));
            m.encode(e, sym[i]);
            e.encodeBits(bits[i], nb[i]);
            m2.encode(e, sym[i] % 5);
        }
        std::vector<uint8_t> out = e.finish();
        RangeDecoder d(out.data(), out.size());
        AdaptiveModel dm(16, 0.3), dm2(5, 0.5, 2);
        bool ok = true;
        for (int i = 0; i < n && ok; i++) {
            ok = dm.decode(d) == sym[i];
            ok = ok && (int)d.decodeBits(nb[i]) == bits[i];
            ok = ok && dm2.decode(d) == sym[i] % 5;
        }
        CHECK(ok, "round trip failed, trial %d n=%d", trial, n);
    }
    {  // efficiency: skewed source within 3% of its entropy
        RangeEncoder e;
        AdaptiveModel m(4, 0.2);
        const int n = 20000;
        double cnt[4] = {0, 0, 0, 0};
        for (int i = 0; i < n; i++) {
            const unsigned u = rnd() % 100;
            const int s = u < 70 ? 0 : u < 90 ? 1 : u < 98 ? 2 : 3;
            cnt[s]++;
            m.encode(e, s);
        }
        double h = 0;
        for (double c : cnt) h -= c * std::log2(c / n);
        const double bytes = (double)e.finish().size();
        std::printf("range coder: %.0f bytes vs entropy %.0f bytes\n", bytes, h / 8);
        CHECK(bytes < h / 8 * 1.03 + 8, "inefficient %.0f vs %.0f", bytes, h / 8);
    }
    std::printf(fails ? "kaalm_rangecoder FAILED\n" : "kaalm_rangecoder OK\n");
    return fails ? 1 : 0;
}
