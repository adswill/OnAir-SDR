// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The shared in-place FFT against the sum it stands for, both precisions, both directions, and the kept Hann table.
#include "dect2/dsp/fft_any.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/dsp/window_table.h"
#include <cstdio>
#include <random>

template <class T> static int check(double limit) {
    int bad = 0;
    std::mt19937 g(5);
    for (size_t n = 1; n <= 2048; n *= 2)
        for (const bool inverse : {false, true}) {
            std::vector<std::complex<T>> x(n);
            for (auto& v : x) v = {(T)((double)g() / 4294967296.0 - 0.5), (T)((double)g() / 4294967296.0 - 0.5)};
            auto y = x;
            dect2::dsp::fftAny(y, inverse);
            double e = 0, p = 0;
            for (size_t k = 0; k < n; k++) {
                std::complex<double> s = 0;
                for (size_t i = 0; i < n; i++) s += std::complex<double>(x[i]) * std::polar(1.0, (inverse ? 2 : -2) * dect2::math::kPi * (double)(i * k % n) / (double)n);
                e += std::norm(s - std::complex<double>(y[k])); p += std::norm(s);
            }
            const double r = std::sqrt(e / p);
            if (!(r < limit)) { printf("FAIL n=%zu inverse=%d error %.2e\n", n, (int)inverse, r); bad++; }
        }
    return bad;
}

int main() {
    int bad = check<double>(1e-12) + check<float>(2e-6);
    for (const int n : {7, 1024}) {
        const float* w = dect2::dsp::hannTable((size_t)n);
        for (int i = 0; i < n; i++) if (w[i] != (float)(0.5 - 0.5 * std::cos(2 * dect2::math::kPi * i / n))) { printf("FAIL window %d at %d\n", n, i); bad++; break; }
        if (w != dect2::dsp::hannTable((size_t)n)) { printf("FAIL the table of %d points was made twice\n", n); bad++; }
    }
    {   // the block mixer against a sine and a cosine per sample, over blocks of every kind of length
        double phase = 0.3, direct = 0.3, worst = 0;
        for (const size_t n : {1000u, 1u, 63u, 64u, 127u, 128u, 129u, 4096u}) {
            std::vector<std::complex<float>> x(n, {0.6f, -0.8f}), y(n);
            dect2::dsp::mixBlock(x.data(), n, y.data(), phase, -0.7312345);
            for (size_t i = 0; i < n; i++, direct -= 0.7312345) worst = std::max(worst, std::abs(std::complex<double>(y[i]) - std::complex<double>(x[i]) * std::polar(1.0, direct)));
        }
        if (!(worst < 2e-6)) { printf("FAIL mixBlock differs by %.2e\n", worst); bad++; }
    }
    puts(bad ? "FAILED" : "PASS");
    return bad != 0;
}
