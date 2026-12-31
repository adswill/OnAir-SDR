// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the Eurobalise receiver costs, against plain work timed on the same machine: noise against the channel filter written as a simple loop,
// and the bit receiver on a repeated short telegram (whose windows pass the parity check of the long format at every bit) against random bits.
#include "dect2/ebicab/ebicab_gen.h"
#include "dect2/ebicab/ebicab_proto.h"
#include "dect2/ebicab/ebicab_rx.h"
#include "dect2/common/stable_random.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

// seconds of one f(). It runs again and again for 0.4 s a round: Windows counts this time in steps of 16 ms, and one f() may need less.
template <class F> static double best(F f) {
    double b = 1e9;
    for (int k = 0; k < 3; k++) {
        const double t0 = threadCpuSecs();
        double t = 0;
        int n = 0;
        do { f(); n++; } while ((t = threadCpuSecs() - t0) < 0.4);
        b = std::min(b, t / n);
    }
    return b;
}

int main() {
    std::mt19937 g(1);
    {   // noise at 10 Msps
        dect2::normal_distribution<float> nd(0, 0.1f);
        std::vector<cf32> x(2000000);
        for (auto& v : x) { const float a = nd(g), b = nd(g); v = cf32(a, b); }
        EbicabReceiver r;
        r.configure(10e6);
        r.setSignalOffset(-1.0e6);
        const double rx = best([&] { for (size_t i = 0; i < x.size(); i += 50000) r.feed(&x[i], 50000); });
        volatile float sink = 0;
        std::vector<float> h(51, 1.f / 51);
        const double ref = best([&] {   // 51 taps for every third sample, one product after the other
            float s = 0;
            for (size_t i = 0; i + 51 <= x.size(); i += 3) {
                float a = 0, b = 0;
                for (size_t k = 0; k < 51; k++) { a += h[k] * x[i + k].real(); b += h[k] * x[i + k].imag(); }
                s += a * b;
            }
            sink = s;
        });
        printf("  noise: %.4f of a core, the plain filter alone %.4f\n", rx / 0.2, ref / 0.2);
        CHECK(rx < ref, "noise costs %.2f of the plain filter", rx / ref);
    }
    {   // bits
        const std::vector<uint8_t> t = ebicabTestTelegram(false, 1202, 0);
        std::vector<uint8_t> rnd(60000);
        for (auto& b : rnd) b = (uint8_t)(g() >> 31);
        int found = 0;
        ebicab::Stream a, b;
        const double tel = best([&] { a.reset(); for (size_t i = 0; i < rnd.size(); i++) found += a.bit(t[i % t.size()]); });
        const double ran = best([&] { b.reset(); for (size_t i = 0; i < rnd.size(); i++) b.bit(rnd[i]); });
        printf("  bits: short telegram %.1f ns, random %.1f ns, %d telegrams\n", tel / 60000 * 1e9, ran / 60000 * 1e9, found);
        CHECK(found > 300, "telegrams %d", found);
        CHECK(tel < 40 * ran, "a repeated short telegram costs %.0f times random bits", tel / ran);
    }
    return testSummary("ebicab cpu");
}
