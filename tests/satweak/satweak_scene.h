// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared by the weak-signal satellite benchmarks: a picture that behaves like a weather picture (the Earth's disc, land and sea,
// clouds at several sizes) and the receiver impairments of a real station (tuning error, drift, phase noise).
#pragma once
#include "dect2/common/ring.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>

namespace satweak_test {

inline float hash2(int x, int y) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return (float)((h ^ (h >> 16)) & 0xFFFF) / 65535.f;
}
inline float vnoise(float x, float y, float cell) {
    const float fx = x / cell, fy = y / cell;
    const int ix = (int)std::floor(fx), iy = (int)std::floor(fy);
    float u = fx - ix, v = fy - iy;
    u = u * u * (3 - 2 * u);
    v = v * v * (3 - 2 * v);
    const float a = hash2(ix, iy), b = hash2(ix + 1, iy), c = hash2(ix, iy + 1), d = hash2(ix + 1, iy + 1);
    return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
}

// x, y in pixels of a disc picture `w` pixels wide; 0 .. 1
inline float scene(float x, float y, int w, int channel = 0) {
    const float r = w * 0.48f, dx = x - w * 0.5f, dy = y - w * 0.5f;
    if (dx * dx + dy * dy > r * r) return 0.03f;
    const float land = vnoise(x + 311.f, y + 97.f, w / 9.f) > 0.55f ? 0.16f : 0.f;
    const float f = 0.50f * vnoise(x, y, 90.f) + 0.27f * vnoise(x + 17.f, y + 5.f, 28.f) + 0.15f * vnoise(x + 71.f, y + 13.f, 9.f) + 0.08f * vnoise(x, y, 3.f);
    float c = (f - 0.45f) / 0.3f;
    c = std::max(0.f, std::min(1.f, c));
    const float v = 0.22f + land + c * 0.62f + 0.03f * (float)channel;
    return std::max(0.f, std::min(1.f, v));
}

// Tuning error that drifts, and oscillator phase noise, on a running stream
struct Impair {
    double rate = 1, offsetHz = 0, driftHzPerS = 0, linewidthHz = 0;
    double phase = 0;
    uint64_t n = 0;
    std::mt19937 rng{12345};
    void apply(dect2::cf32* x, size_t count) {
        if (offsetHz == 0 && driftHzPerS == 0 && linewidthHz == 0) { n += count; return; }
        std::normal_distribution<double> g(0.0, std::sqrt(2 * 3.14159265358979 * linewidthHz / rate) + 1e-300);
        for (size_t i = 0; i < count; i++, n++) {
            const double f = offsetHz + driftHzPerS * (double)n / rate;
            phase += 2 * 3.14159265358979 * f / rate + (linewidthHz > 0 ? g(rng) : 0.0);
            if (phase > 6.283185307179586) phase -= 6.283185307179586;
            else if (phase < -6.283185307179586) phase += 6.283185307179586;
            x[i] *= dect2::cf32((float)std::cos(phase), (float)std::sin(phase));
        }
    }
};

struct Score {
    int rows = 0, wanted = 0;       // picture rows received, and how many were sent
    double sse = 0;                 // over the received rows
    uint64_t pixels = 0;
    double psnr() const { return pixels ? 10 * std::log10(255.0 * 255.0 / std::max(1e-9, sse / (double)pixels)) : 0; }
    void add(const uint8_t* got, const std::vector<uint8_t>& truth) {
        for (size_t i = 0; i < truth.size(); i++) { const double d = (double)got[i] - (double)truth[i]; sse += d * d; }
        pixels += truth.size();
        rows++;
    }
};

} // namespace satweak_test
