// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Two-tone FSK pieces of the HF utility decoders: finding a tone pair of a known shift, and a matched-filter demodulator.
#pragma once
#include "x40_hf.h"

namespace dect2::x40::hf {

struct Pair { bool ok = false; double lo = 0; double conc = 0; };   // lo: the lower tone; conc: share of the nearby signal held by the two tones

inline Pair findPair(const cf32* x, size_t n, double rate, double shift, size_t window = 512) {
    Pair r;
    if (n < window) return r;
    Spectrum s; s.make(x, n, window, rate);
    const double fl = std::max(1.4 * s.floorLevel(), 1e-20), b = s.binHz;
    const int half = std::max(2, (int)std::lround(47.0 / b));
    auto band = [&](double f) { double v = 0; for (int k = -half; k <= half; k++) v += std::max(0.0, s.at(f + k * b) - fl); return v; };
    double best = 0;
    for (double f = -3450; f + shift <= 3450; f += b) {
        const double m = std::min(band(f), band(f + shift));
        if (m > best) { best = m; r.lo = f; }
    }
    const double a = band(r.lo), c = band(r.lo + shift);
    if (best < 2.0 * (2 * half + 1) * fl || std::min(a, c) < 0.08 * std::max(a, c)) return r;
    // finer: the centre of gravity of both tones
    double w = 0, d = 0;
    for (int k = -half; k <= half; k++)
        for (double f : {r.lo, r.lo + shift}) { const double p = std::max(0.0, s.at(f + k * b) - fl); w += p; d += p * k * b; }
    if (w > 0) r.lo += d / w;
    double all = 0;
    for (double f = r.lo - 300; f <= r.lo + shift + 300; f += b) all += std::max(0.0, s.at(f) - fl);
    r.conc = all > 0 ? (a + c) / all : 0;
    r.ok = true;
    return r;
}

struct Soft {
    float d;      // +1: only the lower tone, -1: only the upper one
    float lo, hi; // the two filter outputs (amplitude, one symbol long)
    float amp() const { return std::max(lo, hi); }
};

// Both tones integrated over the last symbol, one result per input sample
class Demod {
public:
    void configure(double rate, double baud, double lo, double hi) {
        len_ = rate / baud;
        const size_t L = (size_t)std::lround(len_);
        for (int t = 0; t < 2; t++) {
            Arm& a = arm_[t];
            const double w = -2 * kPi * (t ? hi : lo) / rate;
            a.step = std::complex<double>(std::cos(w), std::sin(w)); a.osc = 1; a.sum = 0;
            a.ring.assign(L, std::complex<double>());
        }
        pos_ = 0;
    }
    Soft push(cf32 x) {
        float m[2];
        for (int t = 0; t < 2; t++) {
            Arm& a = arm_[t];
            const std::complex<double> v = std::complex<double>(x.real(), x.imag()) * a.osc;
            a.osc *= a.step; a.osc /= std::abs(a.osc);
            a.sum += v - a.ring[pos_]; a.ring[pos_] = v;
            m[t] = (float)(std::abs(a.sum) / (double)a.ring.size());
        }
        if (++pos_ == arm_[0].ring.size()) pos_ = 0;
        return {(m[0] - m[1]) / (m[0] + m[1] + 1e-12f), m[0], m[1]};
    }
    double symbolSamples() const { return len_; }
private:
    struct Arm { std::complex<double> osc{1, 0}, step{1, 0}, sum{0, 0}; std::vector<std::complex<double>> ring; };
    Arm arm_[2];
    size_t pos_ = 0;
    double len_ = 40;
};

// Signal over noise in 3 kHz from the two filter outputs at the symbol instants
struct SnrMeter {
    double s = 0, n = 0;
    void add(const Soft& v) {
        const double w = v.amp(), l = std::min(v.lo, v.hi);
        s += 0.02 * (w * w - s); n += 0.02 * (l * l - n);
    }
    float db(double baud) const { return snrDbOf(std::max(0.0, s - n) / std::max(n, 1e-12) * baud / 3000.0); }
};

} // namespace dect2::x40::hf
