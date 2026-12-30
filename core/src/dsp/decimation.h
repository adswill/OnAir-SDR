// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// How a narrow-band receiver divides the radio's sample rate down: by which whole number, and in which FIR stages. An exact resampler after it
// takes care of the fraction that is left.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace dect2 {

// The whole number that brings fs to between minRate and maxRate. The largest one (the lowest rate) whose prime factors are 7 or less wins, as
// small factors keep the filters short; with none, the one with the smallest largest prime.
inline int pickDecimation(double fs, double minRate, double maxRate) {
    const int hi = std::max(1, (int)std::floor(fs / minRate));
    const int lo = std::max(1, (int)std::floor(fs / maxRate));
    auto largestPrime = [](int v) {
        int lp = 1;
        for (int p = 2; p <= v; p++) while (v % p == 0) { lp = p; v /= p; }
        return lp;
    };
    int best = hi, bestPrime = largestPrime(hi);
    for (int d = hi; d >= lo; d--) {
        const int lp = largestPrime(d);
        if (lp <= 7) return d;
        if (lp < bestPrime) { best = d; bestPrime = lp; }
    }
    return best;
}

// The FIR stages of a decimation by d: its prime factors, largest first, joined while a stage stays at 8 or less.
inline std::vector<int> splitFactors(int d) {
    std::vector<int> primes;
    for (int p = 2; d > 1;) {
        if (d % p == 0) { primes.push_back(p); d /= p; }
        else p++;
    }
    std::sort(primes.rbegin(), primes.rend());
    std::vector<int> stages;
    for (int p : primes) {
        if (!stages.empty() && stages.back() * p <= 8) stages.back() *= p;
        else stages.push_back(p);
    }
    return stages;
}

} // namespace dect2
