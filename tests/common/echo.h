// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Echoes for the OFDM receivers' tests: paths before and after the strongest one, still or turning (Doppler), and white noise.
#pragma once
#include <cmath>
#include <complex>
#include <random>
#include <vector>

namespace echo {
struct Path { long delay; double db, dopplerHz, phase = 2.1; };   // against a path of 0 dB at 0; negative delay: arrives first
// cn: carrier to noise in dB with the noise counted over the whole sample rate
inline std::vector<std::complex<float>> apply(const std::vector<std::complex<float>>& x, const std::vector<Path>& paths, double fs, double cn) {
    std::vector<Path> all = paths; all.push_back({0, 0, 0});
    long early = 0; for (const Path& p : all) early = std::min(early, p.delay);
    std::vector<std::complex<float>> y(x.size());
    for (const Path& p : all) {
        const double a = std::pow(10, p.db / 20); const size_t d = (size_t)(p.delay - early);
        const std::complex<double> turn = std::polar(1.0, 2 * M_PI * p.dopplerHz / fs); std::complex<double> h = std::polar(a, p.delay ? p.phase : 0.0);
        for (size_t i = d; i < x.size(); i++) { y[i] += x[i - d] * std::complex<float>(h); h *= turn; }
    }
    double pw = 0; for (const auto& v : y) pw += std::norm(v);
    std::mt19937 rng(3); std::normal_distribution<float> g(0, (float)std::sqrt(pw / (double)y.size() * std::pow(10, -cn / 10) / 2));
    for (auto& v : y) { const float re = g(rng); v += std::complex<float>(re, g(rng)); }
    return y;
}
}  // namespace echo
