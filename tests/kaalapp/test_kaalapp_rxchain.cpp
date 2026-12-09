// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Regression: connecting the Receive page builds the receive chain at the tuner rate. The width detector sized its 1.536 MHz class buffers with an int product
// (2048 * 1536000) that overflowed, so constructing it threw std::length_error and the program aborted on Connect. This builds the whole chain (AutoReceiver, WidthDetector)
// at the usual tuner rates, with every rate class below and above the input rate, feeds noise and checks that nothing throws and no class above the input rate is evaluated.
#include "auto_rx.h"
#include "width_detect.h"
#include <algorithm>
#include <cstdio>
#include <exception>
#include <random>
#include <vector>

using namespace dect2;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static std::vector<cf32> noise(size_t n, unsigned seed) {
    std::mt19937 g(seed);
    std::normal_distribution<float> d(0.f, 0.1f);
    std::vector<cf32> v(n);
    for (auto& s : v) s = cf32(d(g), d(g));
    return v;
}

int main() {
    const double rates[] = {48000, 96000, 250000, 1024000, 1536000, 2048000, 2400000, 3200000};
    for (double r : rates) {
        try {
            kaalapp::WidthDetector w;
            w.configure(r);
            const std::vector<cf32> x = noise((size_t)r / 2 + 4096, 7);
            for (size_t i = 0; i < x.size(); i += 8192) w.feed(x.data() + i, std::min<size_t>(8192, x.size() - i));
            for (int c = 0; c < kaalapp::kClasses; c++) {
                const int cr = 48000 << c;
                if (cr > r) CHECK(!w.result().classFound[c], "rate %.0f: class %d is above the input rate and must not be found", r, cr);
            }
        } catch (const std::exception& e) { CHECK(false, "WidthDetector at %.0f Hz threw: %s", r, e.what()); }
        try {
            kaalapp::AutoReceiver a;
            a.configure(r);
            const std::vector<cf32> x = noise((size_t)r / 4 + 4096, 11);
            for (size_t i = 0; i < x.size(); i += 8192) a.feed(x.data() + i, std::min<size_t>(8192, x.size() - i));
            a.flush();
            KaalDecoderStatus st;
            a.status(st);
        } catch (const std::exception& e) { CHECK(false, "AutoReceiver at %.0f Hz threw: %s", r, e.what()); }
    }
    printf(g_fail ? "FAILED (%d)\n" : "ok\n", g_fail);
    return g_fail ? 1 : 0;
}
