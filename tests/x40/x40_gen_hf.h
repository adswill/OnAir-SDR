// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals and checks for the HF tone modes: phase-continuous tones, built from the public descriptions.
#pragma once
#include "x40_gen.h"
#include <string>

namespace x40hf {
using x40gen::cf32;

struct Link { double fs = 8000, snr = 10, dial = 0, ppm = 0, drift = 0, offset = 0; bool lsb = false; unsigned seed = 5; };

// marks a symbol with the transmitter off
inline constexpr double kOff = 1e9;

// one tone per symbol, in audio Hz; a second of noise before and three after; snr is signal over noise in 3 kHz
inline std::vector<cf32> tones(const std::vector<double>& hz, double baud, const Link& l) {
    const double dur = hz.size() / baud / (1 + l.ppm * 1e-6);
    const size_t lead = (size_t)l.fs, n = (size_t)(dur * l.fs);
    std::vector<cf32> x(lead + n + 3 * lead, cf32());
    double ph = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = i / l.fs;
        const size_t s = std::min(hz.size() - 1, (size_t)(t * baud * (1 + l.ppm * 1e-6)));
        const double f = (l.lsb ? -hz[s] : hz[s]) + l.dial + l.drift * t + l.offset;
        ph += 2 * x40gen::kPi * f / l.fs;
        if (hz[s] != kOff) x[lead + i] = cf32((float)std::cos(ph), (float)std::sin(ph));
    }
    x40gen::addNoise(x, std::pow(10.0, -l.snr / 10) * l.fs / 3000.0, l.seed);
    return x;
}

inline std::vector<std::string> groups(int n, unsigned seed) {
    x40gen::Rng r(seed);
    std::vector<std::string> g;
    for (int i = 0; i < n; i++) { std::string s; for (int j = 0; j < 5; j++) s += (char)('0' + r.r() % 10); g.push_back(s); }
    return g;
}

// XPA / XPA2 tone numbers of a message
inline std::vector<double> numbers(const std::vector<std::string>& g, bool xpa2) {
    std::vector<int> k;
    for (int i = 0; i < 5; i++) { if (xpa2) k.insert(k.end(), {0, 0, 15, 15}); else k.insert(k.end(), {0, 0, 19, 19}); }
    for (int i = 0; i < 8; i++) k.insert(k.end(), {2, xpa2 ? 4 : 15});
    if (!xpa2) k.push_back(16);
    const int space = xpa2 ? 0 : 4, repeat = xpa2 ? 5 : 17;
    for (const auto& s : g) {
        bool repeated = false;
        for (size_t j = 0; j < s.size(); j++) {
            if (j && s[j] == s[j - 1] && !repeated) { k.push_back(repeat); repeated = true; }
            else { k.push_back(6 + s[j] - '0'); repeated = false; }
        }
        k.push_back(space);
    }
    k.insert(k.end(), {xpa2 ? 3 : 5, repeat});
    std::vector<double> hz;
    for (int v : k) hz.push_back(xpa2 ? 978 + 15.625 * v : 520 + 40.0 * v);
    return hz;
}

// two-tone keying: bit true selects "one", false "zero"
inline std::vector<double> keyed(const std::vector<bool>& bits, double zero, double one) {
    std::vector<double> hz;
    for (bool b : bits) hz.push_back(b ? one : zero);
    return hz;
}

// F01 half bits (send at 400 per second): a second of alternating bits, a short mark, then start, 5 data bits and 1.5 stop bits per character
inline std::vector<bool> f01Bits(const std::string& text) {
    static const int digit[10] = {22, 23, 19, 1, 10, 16, 21, 7, 6, 24};
    std::vector<bool> b;
    auto put = [&](bool v, int halves) { b.insert(b.end(), (size_t)halves, v); };
    for (int i = 0; i < 200; i++) put(i & 1, 2);
    put(true, 40);
    for (char c : text) {
        const int code = c >= '0' && c <= '9' ? digit[c - '0'] : c == ' ' ? 4 : c == '\r' ? 8 : c == '\n' ? 2 : c == '=' ? 30 : c == '+' ? 17 : c == '(' ? 15 : 18;
        put(false, 2);
        for (int i = 0; i < 5; i++) put((code >> i) & 1, 2);
        put(true, 3);
    }
    put(true, 20);
    return b;
}
// five-figure groups, six to a line
inline std::string lines(const std::vector<std::string>& g) {
    std::string s;
    for (size_t i = 0; i < g.size(); i++) s += g[i] + (i % 6 == 5 ? "\r\n" : " ");
    return s;
}

inline std::string allText(const dect2::X40Telemetry& t, const char* kind) {
    std::string s;
    for (auto it = t.rows.rbegin(); it != t.rows.rend(); ++it) if (it->kind == kind) s += it->text + " ";
    return s;
}
inline int found(const std::string& text, const std::vector<std::string>& g) { int n = 0; for (const auto& s : g) n += text.find(s) != std::string::npos; return n; }

inline int fails = 0;
inline void check(bool ok, const char* mode, const char* what, int got) { if (!ok) { printf("FAIL: %s %s (%d)\n", mode, what, got); fails++; } }

// noise and a steady carrier give no rows
inline void quiet(int variant, const char* mode) {
    std::vector<cf32> z(8000 * 60, cf32()); x40gen::addNoise(z, 1.0, 3);
    auto t = x40gen::run(variant, z, 8000);
    check(t.rows.empty(), mode, "rows from noise", (int)t.rows.size());
    std::vector<cf32> c = tones(std::vector<double>(200, 1000.0), 10, Link{});
    t = x40gen::run(variant, c, 8000);
    check(t.rows.empty(), mode, "rows from a carrier", (int)t.rows.size());
}
inline int result(const char* mode) { printf(fails ? "%s: FAILED\n" : "%s: ok\n", mode); return fails ? 1 : 0; }
} // namespace x40hf
