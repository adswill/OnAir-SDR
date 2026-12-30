// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Compares dect2/dsp/scalar_math.h with the formulas the receivers had before (embedded as reference code): the results must be the same bits.
#include "dect2/common/bits.h"
#include "dect2/dsp/scalar_math.h"
#include <cstdio>
#include <cstring>
#include <random>
using namespace dect2;

static int fails = 0;

static void same(double was, double is, const char* what) {
    if (std::memcmp(&was, &is, sizeof was) != 0) {
        printf("FAIL %s: %.17g became %.17g\n", what, was, is);
        fails++;
    }
}

static double medianBySorting(std::vector<double> v) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

static double wrapPiOf(double a) {
    const double kPi = 3.141592653589793;
    while (a > kPi) a -= 2 * kPi;
    while (a < -kPi) a += 2 * kPi;
    return a;
}

static double wrap360Of(double d) {
    d = std::fmod(d, 360.0);
    if (d < 0) d += 360.0;
    return d;
}

int main() {
    std::mt19937 rng(5);
    std::uniform_real_distribution<double> angle(-40, 40), degrees(-1500, 1500), exponent(-35, 12);
    std::uniform_real_distribution<float> soft(-300, 300);
    const double kPi = 3.14159265358979323846;
    const double edges[] = {0.0, -0.0, kPi, -kPi, 2 * kPi, 360.0, -360.0, 1e-13, -1e-13, 1e-12, 1e-30, 1e-31};
    for (int i = 0; i < 200000; i++) {
        const bool edge = i < (int)(sizeof edges / sizeof edges[0]);
        const double a = edge ? edges[i] : angle(rng);
        const double d = edge ? edges[i] : degrees(rng);
        const double p = edge ? edges[i] : std::pow(10.0, exponent(rng));
        const float s = edge ? (float)edges[i] : soft(rng);
        same(wrapPiOf(a), dsp::wrapPi(a), "wrapPi");
        same(wrap360Of(d), dsp::wrap360(d), "wrap360");
        same(10 * std::log10(std::max(p, 1e-30)), dsp::powerDb(p), "powerDb");
        same(std::fabs(a) < 1e-12 ? 1.0 : std::sin(kPi * a) / (kPi * a), dsp::sinc(a), "sinc");
        same(std::max(-127l, std::min(127l, std::lround(s))), dsp::softBit8(s), "softBit8");
        const uint32_t v = rng();
        const uint64_t w = ((uint64_t)rng() << 32) | v;
        same(std::popcount(v), bits::popcount32(v), "popcount32");
        same(std::popcount(w), bits::popcount64(w), "popcount64");
        same(std::popcount(v) & 1, bits::parity32(v), "parity32");
    }
    for (int n = 0; n < 600; n++) {
        std::vector<double> v((size_t)n);
        for (double& x : v) x = n % 3 ? angle(rng) : std::floor(angle(rng));   // every third list has equal values
        same(medianBySorting(v) + 0.0, dsp::upperMedian(v) + 0.0, "upperMedian");
    }
    printf(fails ? "%d differences\n" : "scalar_math: all the same\n", fails);
    return fails ? 1 : 0;
}
