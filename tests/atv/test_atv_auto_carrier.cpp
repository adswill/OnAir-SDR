// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, the vision carrier without any setting: a poor start does not leave the receiver on a wrong line for good, and a channel tuned to
// its vision carrier (on the radio's own centre) is received like any other.
#include "dect2/atv/atv_testkit.h"
#include <cstdio>
#include <random>
using namespace dect2;
using namespace dect2::atvkit;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static Impair noiseUntil(double secs, double sigma, double rate) {
    auto g = std::make_shared<std::mt19937>(7);
    return [=](cf32* x, size_t n, uint64_t first) {
        std::normal_distribution<float> d(0.f, (float)sigma);
        for (size_t i = 0; i < n && (double)(first + i) < secs * rate; i++) x[i] += cf32(d(*g), d(*g));
    };
}
int main() {
    struct Case { const char* name; double cfo, noisy, secs, rate; };
    const Case cases[] = {
        {"clean, channel in the middle (worked before)", 0, 0, 1.5, 10e6},
        {"3 s at C/N 5 dB, then clean", 0, 3, 9, 10e6},
        {"tuned to the vision carrier", 2.75e6, 0, 3, 16e6},
        {"tuned 5 kHz beside the vision carrier", 2.755e6, 0, 3, 16e6},
        {"tuned to it, 12 Msps", 2.75e6, 0, 3, 12e6},
    };
    for (const Case& c : cases) {
        AtvGenConfig g; g.cfoHz = c.cfo; g.rate = c.rate;
        Options o; o.scale = 0.6;
        if (c.noisy > 0) o.impair = noiseUntil(c.noisy, 0.236, g.rate);
        const Run r = run(g, c.secs, o);
        double e = 255, b[8][3];
        if (r.frame && r.tel.state == 2) {
            AtvFormat f; atvMakeFormat(g.sys, g.colour, f);
            AtvCard card(f);
            barColours(*r.frame, card, b);
            e = 0;
            for (int i = 0; i < 8; i++) { float w[3]; atvEbuBar(i, w); for (int k = 0; k < 3; k++) e += std::fabs(b[i][k] - w[k]) * 255 / 24; }
        }
        printf("%-46s colour error %5.1f of 255\n", c.name, e);
        CHECK(e < 8, "%s: the bars are %.1f off, want less than 8", c.name, e);
    }
    printf(fails ? "%d checks failed\n" : "all good\n", fails);
    return fails != 0;
}
