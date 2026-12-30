// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, the sound without any setting: a sound carrier that is weak, late, off its place or too wide is found and played clean.
#include "dect2/atv/atv_testkit.h"
#include <cstdio>
using namespace dect2;
using namespace dect2::atvkit;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Snd { double hz, dB, devKhz, fromSec = 0; bool am = false; };
// a sound carrier of the test's own: 1 kHz, the vision carrier's peak is taken from the picture signal (the generator's is about 0.7 of full scale)
static Impair own(Snd s, double visionHz, double rate) {
    auto ph = std::make_shared<double>(0);
    return [=](cf32* x, size_t n, uint64_t first) {
        const double amp = 0.7 * std::pow(10, s.dB / 20);
        for (size_t i = 0; i < n; i++) {
            const double t = (double)(first + i) / rate, a = std::sin(2 * M_PI * 1000 * t);
            if (t < s.fromSec) continue;
            *ph = std::remainder(*ph + 2 * M_PI * (visionHz + s.hz + (s.am ? 0 : s.devKhz * 1e3 * a)) / rate, 2 * M_PI);
            const double e = amp * (s.am ? 1 + 0.5 * a : 1);
            x[i] += cf32((float)(e * std::cos(*ph)), (float)(e * std::sin(*ph)));
        }
    };
}
// signal to everything else over the last second, dB; -99 when there is no tone
static double sinad(const std::vector<float>& a) {
    if (a.size() < 60000) return -99;
    const size_t n = 48000, o = a.size() - n;
    double c = 0, s = 0, e = 0, m = 0;
    for (size_t i = 0; i < n; i++) m += a[o + i];
    m /= n;
    for (size_t i = 0; i < n; i++) { const double w = 2 * M_PI * 1000 * (double)i / 48000, v = std::clamp((double)a[o + i], -1.0, 1.0); c += (v - m) * std::cos(w); s += (v - m) * std::sin(w); e += v * v; }
    const double p = 2 * (c * c + s * s) / ((double)n * n), r = e / n - p;
    return p < 1e-7 ? -99 : 10 * std::log10(p / std::max(r, 1e-12));
}

int main() {
    struct Case { const char* name; int sys, col; Snd s; double cnr, secs, want; };
    const Case cases[] = {
        {"D/K in place (worked before)", kAtvDK, kAtvPal, {6.5e6, -13, 25}, 40, 2, 40},
        {"D/K 30 dB down", kAtvDK, kAtvPal, {6.5e6, -30, 45}, 40, 2, 35},
        {"M 30 dB down", kAtvM, kAtvNtsc, {4.5e6, -30, 22}, 40, 2, 30},
        {"D/K comes on after 1.2 s", kAtvDK, kAtvPal, {6.5e6, -13, 25, 1.2}, 40, 3.2, 40},
        {"B/G 60 kHz high", kAtvG, kAtvPal, {5.56e6, -13, 25}, 40, 2, 40},
        {"B/G 100 kHz high", kAtvG, kAtvPal, {5.6e6, -13, 25}, 40, 2, 40},
        {"B/G with twice the deviation", kAtvG, kAtvPal, {5.5e6, -13, 100}, 40, 2.5, 40},
        {"L, AM sound, picture under the noise", kAtvL, kAtvSecam, {6.5e6, -10, 0, 0, true}, 15, 5, 12},
    };
    for (const Case& c : cases) {
        AtvGenConfig g; g.sys = c.sys; g.colour = c.col; g.cnrDb = c.cnr; g.soundLevelDb = -90;
        Options o; o.scale = 0.6;
        // where the generator has the vision carrier: 1.25 MHz above the lower edge of the channel
        const double vision = c.sys == kAtvM ? -1.75e6 : -2.75e6;
        o.impair = own(c.s, vision, g.rate);
        const Run r = run(g, c.secs, o);
        const double q = sinad(r.audio);
        printf("%-40s %6.1f dB\n", c.name, q);
        CHECK(q > c.want, "%s: the sound is %.1f dB clean, want more than %.0f", c.name, q, c.want);
    }
    printf(fails ? "%d checks failed\n" : "all good\n", fails);
    return fails != 0;
}
