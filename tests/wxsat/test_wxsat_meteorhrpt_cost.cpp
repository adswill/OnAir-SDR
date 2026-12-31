// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Meteor HRPT must stay cheap: noise goes by between the looks for the carrier, and with a signal the carrier loop and the matched filter
// work on vectors. Measured against a chain of products that each wait for the one before, timed in the same program, so the processor does
// not matter. Simulated only.
#include "dect2/common/stable_random.h"
#include "dect2/wxsat/wxsat_gen.h"
#include "dect2/wxsat/wxsat_proto.h"
#include "dect2/wxsat/wxsat_rx.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
constexpr double kLeast = 0.4;   // s of processor time in each measurement
constexpr double kRate = 6e6;
// products an input sample
#ifdef __APPLE__
constexpr double kMostNoise = 1.5, kMostSignal = 11;   // measured: 0.49 and 8.9; before the vectors 13.0, without the rest on noise about 13
#else
constexpr double kMostNoise = 2.5, kMostSignal = 45;   // the other compilers need more of the same chain
#endif

static double product() {   // seconds for one
    volatile float seed = 1.0000001f;
    const float m = seed;
    float v = 1;
    double n = 0, t = 0;
    const double t0 = threadCpuSecs();
    while (t < kLeast) {
        for (int k = 0; k < 1000000; k++) v = v * m + 1e-9f;
        if (v > 1e6f) v = 1;
        n += 1000000;
        t = threadCpuSecs() - t0;
    }
    seed = v;
    return t / n;
}

static double perSample(WxsatReceiver& rx, const std::vector<cf32>& x) {   // seconds
    double t = 0, n = 0;
    const double t0 = threadCpuSecs();
    while (t < kLeast) {
        for (size_t i = 0; i < x.size(); i += 65536) rx.feed(&x[i], std::min<size_t>(65536, x.size() - i));
        n += (double)x.size();
        t = threadCpuSecs() - t0;
    }
    return t / n;
}

int main() {
    int fails = 0;
    std::vector<cf32> noise((size_t)1 << 22), signal((size_t)1 << 22);
    std::mt19937 rng(5);
    dect2::normal_distribution<float> nd(0.f, 0.3f);
    for (auto& x : noise) { const float a = nd(rng), b = nd(rng); x = cf32(a, b); }
    WxsatGenConfig g;
    g.profile = kWxMeteorHrpt; g.rate = kRate; g.snrDb = 12; g.cfoHz = 20e3; g.clockPpm = 10;
    WxsatGenerator gen(g);
    gen.generate(signal.data(), signal.size());

    WxsatReceiver quiet(kWxMeteorHrpt), busy(kWxMeteorHrpt);
    quiet.configure(kRate); busy.configure(kRate);
    double idle = 1e9, work = 1e9;
    for (int k = 0; k < 3; k++) {   // the best of three: other programs run too
        double one = product();
        idle = std::min(idle, perSample(quiet, noise) / one);
        one = product();
        work = std::min(work, perSample(busy, signal) / one);
    }
    WxsatTelemetry t;
    busy.flush(); busy.telemetry(t, 0);
    printf("meteorhrpt: noise %.3f, signal %.3f products a sample, %llu frames\n", idle, work, (unsigned long long)t.blocksOk);
    if (t.blocksOk < 100) { printf("FAIL: the signal was not received\n"); fails++; }
    if (!cpuClockCoarse() && idle > kMostNoise) { printf("FAIL: noise costs more than %.2f\n", kMostNoise); fails++; }
    if (!cpuClockCoarse() && work > kMostSignal) { printf("FAIL: a signal costs more than %.2f\n", kMostSignal); fails++; }
    return fails ? 1 : 0;
}
