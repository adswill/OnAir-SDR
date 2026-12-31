// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The cost of the 802.15.4 receivers on noise, against the plain way to look for chips: every sample at 8 Msps on its own (angle, running mean, 32
// chips against the preamble), without any filter. Zigbee has to take less than 1.1 of that, WirelessHART on three channels less than 1.55 of three.
// In blocks they take up to 0.7 and 1.1 (clang; 0.2 and 0.3 with GCC, whose plain search is slower), one sample at a time it was 1.7 and 2.2 or more.
#include "dect2/common/bits.h"
#include "dect2/common/stable_random.h"
#include "dect2/dsp/fast_phase.h"
#include "dect2/whart/whart_rx.h"
#include "dect2/zigbee/zigbee_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

static volatile uint32_t sink;

static void plainSearch(const std::vector<cf32>& x, size_t n) {
    cf32 last[4] = {};
    float mean[128] = {}, avg = 0;
    double sum = 0;
    uint32_t reg[4] = {}, hits = 0;
    for (size_t g = 0; g < n; g++) {
        const cf32 y = x[g % x.size()], p = last[g & 3];
        last[g & 3] = y;
        const float re = y.real() * p.real() + y.imag() * p.imag(), im = y.imag() * p.real() - y.real() * p.imag();
        const float v = fastAtan2(im, re);
        avg += (std::sqrt(re * re + im * im) - avg) * (1.f / 256);
        sum += v - mean[g & 127]; mean[g & 127] = v;
        reg[g & 3] = reg[g & 3] << 1 | (v > (float)(sum / 128) ? 1u : 0u);
        hits += bits::popcount32(reg[g & 3] ^ 0xE077AE6Cu) <= 7;
    }
    sink = hits + (uint32_t)avg;
}

template <class F> static double cheapest(F f) {
    double best = 1e9;
    for (int k = 0; k < 4; k++) { const double t = threadCpuSecs(); f(); best = std::min(best, threadCpuSecs() - t); }
    return best;
}

int main() {
    std::mt19937 rng(5);
    dect2::normal_distribution<float> noise(0.f, 0.1f);
    std::vector<cf32> x(1 << 20);
    for (auto& s : x) { const float a = noise(rng), b = noise(rng); s = cf32(a, b); }
    const double secs = cpuClockCoarse() ? 2.0 : 0.4;
    const auto feed = [&](auto& r, double rate) { for (size_t i = 0; i < (size_t)(secs * rate); i += 65536) r.feed(&x[i % x.size()], 65536); };
    const double plain = cheapest([&] { plainSearch(x, (size_t)(secs * 8e6)); });
    ZigbeeReceiver z;
    z.configure(4e6); z.setSignalOffset(-1e6);
    const double zigbee = cheapest([&] { feed(z, 4e6); });
    WhartReceiver w;
    w.configure(20e6); w.setCenterHz(2440e6);
    const double whart = cheapest([&] { feed(w, 20e6); });
    printf("  of the plain search: Zigbee %.2f, WirelessHART %.2f for each of 3 channels\n", zigbee / plain, whart / plain / 3);
    CHECK(zigbee < 1.1 * plain, "Zigbee on noise: %.2f of the plain search", zigbee / plain);
    CHECK(whart < 1.55 * 3 * plain, "WirelessHART on noise: %.2f of three plain searches", whart / plain / 3);
    return testSummary("whart cpu");
}
