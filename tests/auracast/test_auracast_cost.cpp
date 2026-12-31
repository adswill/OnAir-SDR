// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the Auracast receiver costs on noise and with a broadcast, against a chain of dependent products timed in the same program: the ratio says
// little about the machine and much about the code. A channel with nothing on it must not be demodulated.
#include "dect2/auracast/auracast_gen.h"
#include "dect2/auracast/auracast_rx.h"
#include "dect2/dsp/gen_util.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <vector>
using namespace dect2;

static constexpr double kLeast = 0.4;   // seconds of processor time per measurement

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < kLeast) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

static double sampleNs(const std::vector<cf32>& x) {
    AuracastReceiver rx;
    rx.configure(16e6, 2440e6);
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < kLeast) {
        for (size_t i = 0; i < x.size(); i += 16384) rx.feed(&x[i], std::min<size_t>(16384, x.size() - i));
        n += (double)x.size();
        t = processCpuSecs();
    }
    return (t - t0) / n * 1e9;
}

int main() {
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    auracast::GenConfig g;
    g.rate = 16e6; g.centerHz = 2440e6; g.advChannel = 16; g.syncChannel = 18; g.seconds = 0.2; g.snrDb = 25;
    const std::vector<cf32> busy = auracast::makeCapture(g);
    std::vector<cf32> idle(busy.size());
    genutil::NoiseSource(5).add(idle.data(), idle.size(), 0.05f);

    AuracastReceiver rx;
    rx.configure(16e6, 2440e6);
    rx.feed(busy.data(), busy.size());
    const auto b = rx.broadcasts();
    CHECK(b.size() == 1 && b[0].announcements >= 9 && b[0].periodics >= 9, "the broadcast is not received");

    const double chain = chainNs();
    const struct { const char* name; const std::vector<cf32>& x; double most; } cases[] = {{"noise", idle, 3}, {"broadcast", busy, 3.6}};
    for (const auto& c : cases) {
        double least = 1e9;
        for (int k = 0; k < 3; k++) least = std::min(least, sampleNs(c.x) / chain);
        printf("  %s: a sample costs %.2f products\n", c.name, least);
        CHECK(least < c.most * room, "%s: a sample costs %.2f products", c.name, least);
    }
    return testSummary("auracast cost");
}
