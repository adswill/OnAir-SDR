// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATSC 1.0 (8-VSB) through echoes as strong as the signal, through the real AtscReceiver at 10 Msps with a tuning error, a sample clock error and
// 8 bit samples: single echoes near 0 dB before and after the main path, twelve paths of the same mean strength, an echo that turns at 60 Hz (an
// aeroplane), two transmitters on one channel, and an echo that comes up while the receiver is running.
// At least 90 % of the packets after the first 0.5 s have to be right, and none may be wrong.
//   test_atsc_echo [part of a name]
#include "dect2/atsc/atsc.h"
#include "dect2/atsc/atsc_gen.h"
#include "dect2/atsc/atsc_rx.h"
#include "dect2/common/stable_random.h"
#include "dect2/dvbt/dvbt_gen.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <random>
#include <set>
#include <string>
#include <vector>
#include "../common/impair.h"
using namespace dect2;

static constexpr double kRate = 10e6, kSec = 0.9, kSkip = 0.5, kPi = 3.14159265358979323846;
struct Path { double us, attDb, deg, hz, from = 0; };   // from: seconds, the path fades in over 20 ms

static std::vector<cf32> channel(const std::vector<cf32>& x, const std::vector<Path>& paths) {
    double first = 1e9;
    for (const Path& p : paths) first = std::min(first, p.us);
    constexpr int H = 12;
    std::vector<cf32> y(x.size(), cf32(0, 0));
    for (const Path& p : paths) {
        const double d = (p.us - first) * 1e-6 * kRate, fr = d - std::floor(d), g = std::pow(10.0, -p.attDb / 20);
        const long di = (long)std::floor(d);
        float h[2 * H];   // windowed sinc: h[k] multiplies x[n - di - k + H - 1]
        double sum = 0;
        for (int k = 0; k < 2 * H; k++) {
            const double t = k - H + 1 - fr, u = (double)k / (2 * H - 1);
            const double v = (std::fabs(t) < 1e-9 ? 1.0 : std::sin(kPi * t) / (kPi * t)) * (0.42 - 0.5 * std::cos(2 * kPi * u) + 0.08 * std::cos(4 * kPi * u));
            h[k] = (float)v; sum += v;
        }
        for (float& v : h) v = (float)(v / sum);
        for (long n = 0; n < (long)x.size(); n++) {
            const double s = std::max(0.0, std::min(1.0, p.from > 0 ? ((double)n / kRate - p.from) / 0.02 : 1.0));
            if (s == 0) continue;
            cf32 a(0, 0);
            for (int k = 0; k < 2 * H; k++) { const long i = n - di - k + H - 1; if (i >= 0 && i < (long)x.size()) a += h[k] * x[(size_t)i]; }
            const double w = p.deg * kPi / 180 + 2 * kPi * p.hz * (double)n / kRate;
            y[(size_t)n] += a * cf32((float)(s * g * std::cos(w)), (float)(s * g * std::sin(w)));
        }
    }
    return y;
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    struct Case { const char* name; double snr; std::vector<Path> paths; };
    std::vector<Path> many;
    {
        std::mt19937 g(3);
        dect2::normal_distribution<float> N(0.f, 1.f);
        for (int k = 0; k < 12; k++) { const double a = N(g), b = N(g), us = (double)(g() >> 8) / 16777216.0 * 15; many.push_back({us, -10 * std::log10((a * a + b * b) / 2 + 1e-9) + us * 0.4, std::atan2(b, a) * 180 / kPi, 0}); }
    }
    const std::vector<Case> cases = {
        {"no echo", 17, {{0, 0, 0, 0}}},
        {"echo 5 us after, -0.5 dB", 24, {{0, 0, 0, 0}, {5, 0.5, 30, 0.05}}},
        {"echo 5 us before, -0.5 dB", 24, {{0, 0, 0, 0}, {-5, 0.5, 30, 0.05}}},
        {"echo 15 us before, -1 dB", 25, {{0, 0, 0, 0}, {-15, 1, 30, 0}}},
        {"echo 30 us after, 0 dB", 28, {{0, 0, 0, 0}, {30, 0, 70, 0}}},
        {"echo 20 us after, 0 dB", 21, {{0, 0, 0, 0}, {20, 0, 140, 0}}},
        {"twelve paths in 15 us", 28, many},
        {"echo 3 us after, -12 dB, turning at 60 Hz", 24, {{0, 0, 0, 0}, {3, 12, 0, 60}}},
        {"two transmitters 8 us apart, -1 dB, 1 Hz apart", 28, {{0, 0, 0, 0}, {8, 1, 0, 1}}},
        {"echo 6 us after, -1 dB, from 0.3 s on", 26, {{0, 0, 0, 0}, {6, 1, 200, 0, 0.3}}},
    };
    std::vector<cf32> clean;
    { atsc::ChannelConfig cc; atsc::Generator gen(dvbt::testTsSource(), cc, kRate, 1); gen.generate((size_t)(kSec * kRate), clean); }
    std::set<std::string> ref;
    { auto src = dvbt::testTsSource(); for (int i = 0; i < 20000; i++) { uint8_t p[188]; src(p); p[0] = 0x47; ref.insert(std::string((char*)p, 188)); } }
    int fails = 0;
    for (const Case& c : cases) {
        if (argc > 1 && !std::strstr(c.name, argv[1])) continue;
        std::vector<cf32> x = impair::clock(channel(clean, c.paths), 12);
        impair::shift(x, 3700, kRate);
        double p = 0;
        for (const cf32& v : x) p += std::norm(v);
        p /= (double)x.size();
        std::mt19937 rng(5);
        dect2::normal_distribution<float> n(0.f, (float)std::sqrt(p * std::pow(10.0, -c.snr / 10) * kRate / 5.381e6 / 2));
        const float g = 0.2f / (float)std::sqrt(p);
        auto q = [&](float v) { return std::round(std::max(-1.f, std::min(1.f, v * g)) * 127.f) / 127.f; };
        for (cf32& v : x) { const float a = v.real() + n(rng), b = v.imag() + n(rng); v = cf32(q(a), q(b)); }
        AtscReceiver rx;
        rx.configure(kRate);
        rx.setBlocking(true);
        size_t good = 0, wrong = 0, fed = 0;
        rx.setPacketCallback([&](const uint8_t* d, size_t k, double) {
            for (size_t i = 0; i < k; i++) {
                if (d[188 * i + 1] & 0x80) continue;   // flagged as damaged
                const bool ok = ref.count(std::string((const char*)d + 188 * i, 188)) != 0;
                wrong += !ok;
                good += ok && (double)fed > kSkip * kRate;
            }
        });
        for (size_t i = 0; i < x.size(); i += 65536) { const size_t k = std::min<size_t>(65536, x.size() - i); fed = i; rx.feed(x.data() + i, k); }
        rx.flush();
        const double want = (kSec - kSkip) * 312.0 / (atsc::kFieldSyms / atsc::kSymbolRate), share = std::min(1.0, (double)good / (0.85 * want));   // up to two fields are still inside at the end
        const bool ok = share >= 0.9 && !wrong;
        fails += !ok;
        printf("%s %-48s %2.0f dB: %5.1f %% good, %zu wrong\n", ok ? "ok  " : "FAIL", c.name, c.snr, 100 * share, wrong);
    }
    printf(fails ? "atsc_echo: %d FAILED\n" : "atsc_echo: all passed\n", fails);
    return fails ? 1 : 0;
}
