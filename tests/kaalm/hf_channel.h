// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test helper: a Watterson style HF channel simulator for real audio-rate passband signals.
// Two equal-power paths (delay spread, Rayleigh fading with a Gaussian Doppler spectrum whose 2-sigma width is dopplerHz), an optional
// carrier offset, and AWGN. The fading is applied to the analytic signal, so the delay is exact for any carrier frequency.
// SNR is measured against the noise inside the occupied band: P_signal / (N0 * bandHz). snr2500() converts to the usual 2.5 kHz reference.
#pragma once
#include "dect2/kaalm/ofdm.h"
#include <cmath>
#include <cstdint>
#include <vector>

namespace kaalmtest {

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull) { for (int i = 0; i < 4; i++) next(); }
    uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
    double uni() { return (double)(next() >> 11) * (1.0 / 9007199254740992.0); }
    double gauss() {
        double u1 = uni(), u2 = uni();
        if (u1 < 1e-300) u1 = 1e-300;
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2 * 3.14159265358979323846 * u2);
    }
};

inline double snr2500(double bandSnrDb, double bandHz) { return bandSnrDb + 10 * std::log10(bandHz / 2500.0); }

struct Watterson {
    double fs = 48000;
    bool fading = false;      // false: single clean path (AWGN only)
    double delayMs = 1.0;     // delay of the second path
    double dopplerHz = 0.5;   // Doppler spread (2 sigma)
    double cfoHz = 0;         // carrier offset applied to the received signal
};

// Sum of sinusoids with Gaussian distributed frequencies: unit-power complex gain with a Gaussian Doppler spectrum.
class FadingTap {
public:
    FadingTap(Rng& r, double dopplerHz, int M = 32) : f_(M), ph_(M) {
        for (int i = 0; i < M; i++) { f_[i] = r.gauss() * dopplerHz / 2.0; ph_[i] = r.uni() * 2 * 3.14159265358979323846; }
    }
    std::complex<float> at(double t) const {
        std::complex<double> g = 0;
        for (size_t i = 0; i < f_.size(); i++) g += std::polar(1.0, 2 * 3.14159265358979323846 * f_[i] * t + ph_[i]);
        return std::complex<float>(g / std::sqrt((double)f_.size()));
    }
private:
    std::vector<double> f_, ph_;
};

// Passes x through the channel and adds noise so that the band SNR is bandSnrDb. sigPower is the mean power of the clean signal (measured when <= 0).
inline std::vector<float> applyChannel(const std::vector<float>& x, const Watterson& w, double bandSnrDb, double bandHz, Rng& rng, double sigPower = 0) {
    const size_t n = x.size();
    if (sigPower <= 0) {
        double e = 0, cnt = 0;
        for (float v : x) if (v != 0.f) { e += (double)v * v; cnt++; }
        sigPower = cnt > 0 ? e / cnt : 1;
    }
    std::vector<float> y(n);
    const double dphi = 2 * 3.14159265358979323846 * w.cfoHz / w.fs;
    if (!w.fading && w.cfoHz == 0) {
        y = x;
    } else {
        const std::vector<dect2::kaalm::cf> z = dect2::kaalm::analyticSignal(x.data(), n);
        FadingTap t1(rng, w.dopplerHz), t2(rng, w.dopplerHz);
        const long D = (long)std::lround(w.delayMs * 1e-3 * w.fs);
        const int step = 64;   // fading gains vary slowly: evaluate every 64 samples and interpolate linearly
        std::complex<float> g1(1, 0), g2(0, 0), g1n, g2n;
        for (size_t i = 0; i < n; i++) {
            if (w.fading) {
                if (i % step == 0) {
                    const double t0 = (double)i / w.fs, t1s = (double)(i + step) / w.fs;
                    g1 = (i == 0) ? t1.at(t0) : g1n; g2 = (i == 0) ? t2.at(t0) : g2n;
                    g1n = t1.at(t1s); g2n = t2.at(t1s);
                }
                const float u = (float)(i % step) / step;
                const std::complex<float> a = (g1 * (1 - u) + g1n * u) * 0.70710678f, b = (g2 * (1 - u) + g2n * u) * 0.70710678f;
                const std::complex<float> zd = (long)i >= D ? z[i - D] : std::complex<float>(0, 0);
                const std::complex<float> v = a * z[i] + b * zd;
                y[i] = (v * std::polar(1.0f, (float)(dphi * (double)i))).real();
            } else {
                y[i] = (z[i] * std::polar(1.0f, (float)(dphi * (double)i))).real();
            }
        }
    }
    const double snr = std::pow(10.0, bandSnrDb / 10.0);
    const double n0Var = sigPower * (w.fs / 2.0 / bandHz) / snr;   // variance per real sample over the full 0..fs/2 band
    const double sd = std::sqrt(n0Var);
    for (size_t i = 0; i < n; i++) y[i] += (float)(sd * rng.gauss());
    return y;
}

}  // namespace kaalmtest
