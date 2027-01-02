// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the ATSC 3.0 receiver costs with a good signal (6 MHz, 8K, QPSK, a frame every 50 ms, at 10 Msamples/s): against a chain of dependent
// products timed in the same program, so that the ratio says little about the machine and much about the code. After the first frame a bootstrap is
// looked for where the frame before says it begins, and only a jump of the signal brings the wide search back: both are checked.
#include "dect2/atsc3/atsc3_frame.h"
#include "dect2/atsc3/atsc3_sync.h"
#include "dect2/common/stable_random.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::atsc3;

static const double kRate = 10e6;

static double chainNs(double secs) {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < secs) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = threadCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

// one bootstrap and its frame at kRate, unit power
static std::vector<cf32> oneFrame(int version) {
    FrameSetup fs;
    fs.bs.minorVersion = version; fs.bs.systemBandwidth = 0; fs.bs.bsrCoefficient = 2; fs.bs.numSymbols = 4; fs.bs.minTimeToNext = 0; fs.bs.preambleStructure = 10;
    fs.fftCode = 0; fs.guardCode = 5; fs.spPattern = 4; fs.l1DetailMode = 2; fs.numSymbols = 36; fs.sbsNullCells = 16;
    FramePlp p;
    p.id = 1; p.fecType = 0; p.mod = 0; p.cod = 1;
    const Bicm b(plpBicm(p));
    std::mt19937 rng(5);
    for (int i = 0; i < 12; i++) {
        std::vector<uint8_t> d((size_t)b.kPayload() / 8);
        for (auto& v : d) v = (uint8_t)rng();
        d[0] = 0;
        p.bbPackets.push_back(d);
    }
    std::vector<cf32> f = buildFrame(fs, {p}), a, d;
    const auto boot = generateBootstrap(fs.bs);
    double pw = 0;
    for (auto& v : f) pw += std::norm(v);
    for (auto& v : f) v *= (float)std::sqrt((double)f.size() / pw);
    const double fr = postBootstrapRate(fs.bs), at = (double)boot.size() / kBootstrapRate * kRate;
    const size_t i0 = (size_t)std::ceil(at);
    resampleExact(boot.data(), boot.size(), kBootstrapRate, kRate, a);
    resampleExact(f.data(), f.size(), fr, kRate, d, ((double)i0 - at) * fr / kRate);
    a.resize(i0);
    a.insert(a.end(), d.begin(), d.end());
    return a;
}

int main() {
    const std::vector<cf32> first = oneFrame(0), second = oneFrame(1);
    CHECK(first.size() > 400000 && second.size() == first.size(), "the frames have %zu and %zu samples", first.size(), second.size());
    // 1.2 s of one bootstrap version, then, from the middle of a frame on, 0.6 s of another
    const size_t change = (size_t)(1.2 * kRate), all = (size_t)(1.8 * kRate);
    std::vector<cf32> x(all);
    for (size_t i = 0; i < all; i++) x[i] = i < change ? first[(i + 1000) % first.size()] : second[(i + 7000) % second.size()];
    std::mt19937 rng(3);
    dect2::normal_distribution<float> g(0.f, (float)std::sqrt(0.01 * kRate / kBootstrapRate / 2));   // 20 dB
    for (cf32& v : x) { const float re = g(rng); v += cf32(re, g(rng)); }

#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;   // as the other cost tests
#endif
    // a busy machine only ever adds to the cost (the same code gave 22 to 26 products on shared Macs): when a run is over the limit the whole
    // measurement is taken again, three times at most, and the cheapest counts. Code that became slower is over the limit every time
    double least = 1e9;
    for (int run = 0; run < 3 && least >= 23 * room; run++) {
        Atsc3Receiver rx;
        rx.setDecodeAllPlps(true);
        Atsc3Sync s(kRate, &rx);
        const size_t block = 100000, warm = (size_t)(0.2 * kRate);
        double cost = 0, chain = 0;   // the product is timed between the blocks: a machine that changes its speed half way slows both alike
        double t0 = 0, calib = 0;
        int timed = 0;
        long before = 0, bad = 0;
        for (size_t i = 0; i < all; i += block) {
            if (i == warm) t0 = processCpuSecs();
            if (i == change) { cost = (processCpuSecs() - t0 - calib) * 1e9 / (double)(change - warm); before = rx.stats().bbPackets; bad = rx.stats().bbBad; }
            s.push(&x[i], std::min(block, all - i));
            if (i < warm || i >= change) continue;
            const double c0 = threadCpuSecs();
            chain += chainNs(0.01);
            calib += threadCpuSecs() - c0;
            timed++;
        }
        chain /= timed;
        const long after = rx.stats().bbPackets - before;
        printf("  one product %.2f ns; a sample costs %.1f products (%ld packets, %ld bad), %ld packets after the change\n", chain, cost / chain, before, bad, after);
        CHECK(before >= 12 * 20 && bad == 0, "%ld good packets and %ld bad ones", before, bad);
        CHECK(after >= 12 * 8, "only %ld packets after the bootstrap changed its version", after);
        least = std::min(least, cost / chain);
    }
    CHECK(least < 23 * room, "a sample costs %.1f products", least);
    return testSummary("atsc3 cost");
}
