// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The shared K = 7 add-compare-select for float soft values (viterbi27_float.h) against the plain loop it replaced, state by state: the same
// metrics to the last bit and the same decisions, with two and three polynomials, both ways of taking the best metric off, and states that
// cannot be reached yet. Prints the time of a step.
#include "dect2/dsp/viterbi27_float.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using namespace dect2;

static void plain(const uint32_t* poly, int n, float one, const float* soft, size_t steps, float* pm, uint8_t* dec, float limit) {
    float nm[64];
    for (size_t t = 0; t < steps; t++) {
        for (int ns = 0; ns < 64; ns++) {
            float best = -1e30f; int bx = 0;
            for (int x = 0; x < 2; x++) {
                const uint32_t old = (uint32_t)(ns & 31) << 1 | (uint32_t)x, reg = (uint32_t)(ns >> 5) << 6 | old;
                float m = pm[old];
                for (int i = 0; i < n; i++) m += __builtin_parity(reg & poly[i]) ? one * soft[t * (size_t)n + (size_t)i] : -one * soft[t * (size_t)n + (size_t)i];
                if (m > best) { best = m; bx = x; }
            }
            nm[ns] = best; dec[t * 64 + (size_t)ns] = (uint8_t)bx;
        }
        const float top = *std::max_element(nm, nm + 64);
        for (int s = 0; s < 64; s++) pm[s] = limit <= 0 ? nm[s] - top : top > limit && nm[s] > -5e29f ? nm[s] - top : nm[s];
    }
}

int main() {
    int fails = 0;
    std::mt19937 rng(5);
    std::normal_distribution<float> noise(0.f, 1.f);
    const struct { uint32_t poly[3]; int n; float one; const char* name; } kinds[] = {
        {{0x5B, 0x79, 0}, 2, 1.f, "HaLow"}, {{0133, 0171, 0165}, 3, -1.f, "LTE"}, {{0171, 0133, 0}, 2, -1.f, "GNSS"}};
    for (const auto& k : kinds) for (float limit : {0.f, 40.f}) for (int start = -1; start < 64; start += 21) {
        const size_t steps = 700;
        std::vector<float> soft(steps * (size_t)k.n);
        for (auto& v : soft) v = noise(rng) * 3.f + (rng() & 1 ? 2.f : -2.f);
        for (size_t i = 100; i < 130; i++) soft[i] = 0.f;   // erased bits: ties
        float a[64], b[64];
        for (int s = 0; s < 64; s++) a[s] = b[s] = start < 0 || s == start ? 0.f : limit > 0 ? -1e30f : -1e9f;
        std::vector<uint8_t> da(steps * 64), db(steps * 64);
        plain(k.poly, k.n, k.one, soft.data(), steps, a, da.data(), limit);
        const dsp::K7Signs sg(k.poly, k.n, k.one);
        dsp::k7Forward(sg, soft.data(), 300, b, db.data(), limit);   // in two runs: the metrics carry over
        dsp::k7Forward(sg, soft.data() + 300 * (size_t)k.n, steps - 300, b, db.data() + 300 * 64, limit);
        if (std::memcmp(a, b, sizeof a) != 0 || da != db) { printf("FAIL: %s limit %.0f start %d differs from the plain loop\n", k.name, limit, start); fails++; }
    }
    {
        const size_t steps = 20000;
        std::vector<float> soft(steps * 2); for (auto& v : soft) v = noise(rng);
        std::vector<uint8_t> d(steps * 64); float pm[64] = {};
        const dsp::K7Signs sg(kinds[0].poly, 2, 1.f);
        double ns[2];
        for (int w = 0; w < 2; w++) {
            const auto t0 = std::chrono::steady_clock::now();
            if (w) dsp::k7Forward(sg, soft.data(), steps, pm, d.data()); else plain(kinds[0].poly, 2, 1.f, soft.data(), steps, pm, d.data(), 0);
            ns[w] = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() / (double)steps * 1e9;
        }
        printf("a step: plain %.0f ns, vectors %.0f ns\n", ns[0], ns[1]);
    }
    printf(fails ? "viterbi27 float: %d FAILED\n" : "viterbi27 float: all passed\n", fails);
    return fails ? 1 : 0;
}
