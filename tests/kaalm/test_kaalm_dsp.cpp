// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M codec building blocks: FFT vs DFT, DCT-IV vs direct sum, perfect reconstruction with window switching, resampler tone error.
#include "dect2/kaalm/music_codec.h"

#include <cmath>
#include <cstdio>
#include <utility>

using namespace dect2::kaalm;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
static double rnd() { static unsigned s = 1; s = s * 1664525u + 1013904223u; return (s >> 8) / 8388608.0 - 1.0; }

int main() {
    const double pi = 3.14159265358979323846;
    for (int n : {60, 80, 240, 320}) {
        Fft f(n);
        std::vector<std::complex<double>> a(n), b(n);
        for (auto& v : a) v = {rnd(), rnd()};
        f.transform(a.data(), b.data());
        double e = 0;
        for (int k = 0; k < n; k += 7) {
            std::complex<double> s = 0;
            for (int i = 0; i < n; i++) s += a[i] * std::polar(1.0, -2 * pi * i * k / n);
            e = std::fmax(e, std::abs(s - b[k]));
        }
        CHECK(e < 1e-9, "fft %d err %g", n, e);
    }
    {
        Mdct m(64);
        std::vector<double> v(64), o(64);
        for (auto& x : v) x = rnd();
        m.dct4(v.data(), o.data());
        double e = 0;
        for (int k = 0; k < 64; k++) {
            double s = 0;
            for (int i = 0; i < 64; i++) s += v[i] * std::cos(pi / 64 * (i + 0.5) * (k + 0.5));
            e = std::fmax(e, std::fabs(s * std::sqrt(2.0 / 64) - o[k]));
        }
        CHECK(e < 1e-9, "dct4 err %g", e);
    }
    for (int n : {480, 640}) {  // perfect reconstruction with random window switching
        LappedTransform lt(n);
        const int blocks = 40;
        std::vector<char> sh(blocks + 2, 0);
        for (int i = 1; i < blocks; i++) sh[i] = rnd() > 0.4;
        std::vector<double> x((blocks + 2) * n), y(x.size(), 0.0);
        for (auto& v : x) v = rnd() * 1000;
        std::vector<double> spec(n), o(2 * n);
        for (int i = 0; i < blocks; i++) {
            const bool s = sh[i], l = i > 0 && sh[i - 1], r = sh[i + 1];
            lt.forward(&x[(size_t)i * n], s, l, r, spec.data());
            lt.inverse(spec.data(), s, l, r, o.data());
            for (int j = 0; j < 2 * n; j++) y[(size_t)i * n + j] += o[j];
        }
        double e = 0;
        for (int j = n; j < (blocks - 1) * n; j++) e = std::fmax(e, std::fabs(x[j] - y[j]));
        CHECK(e < 1e-6, "PR n=%d err %g", n, e);
    }
    for (auto rates : {std::pair<int, int>{48000, 24000}, {44100, 32000}, {24000, 48000}}) {
        Resampler r(rates.first, rates.second);
        std::vector<double> in(rates.first), out;  // 1 s of 1 kHz
        for (size_t i = 0; i < in.size(); i++) in[i] = std::sin(2 * pi * 1000.0 * i / rates.first);
        r.process(in.data(), in.size(), out);
        r.flush(out);
        double e = 0;
        for (size_t m = 2000; m + 2000 < out.size(); m++) e = std::fmax(e, std::fabs(out[m] - std::sin(2 * pi * 1000.0 * m / rates.second)));
        CHECK(out.size() == (size_t)rates.second, "resampler length %zu", out.size());
        CHECK(e < 2e-3, "resampler %d->%d err %g", rates.first, rates.second, e);
    }
    std::printf(fails ? "kaalm_dsp FAILED\n" : "kaalm_dsp OK\n");
    return fails ? 1 : 0;
}
