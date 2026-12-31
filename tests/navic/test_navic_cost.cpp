// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the NavIC receiver costs, on noise (the search alone) and with four satellites tracked. The measure is a chain of dependent products timed in
// the same program: a processor that is slower or shared is slower at both.
#include "dect2/navic/navic.h"
#include "../common/cpu_time.h"
#include <cstdio>
#include <vector>
using namespace dect2;

static double chainSeconds(double atLeast, uint64_t* steps) {
    volatile double seed = 1.0000001;
    double x = seed;
    const double f = seed, t0 = threadCpuSecs();
    double t = 0;
    *steps = 0;
    while ((t = threadCpuSecs() - t0) < atLeast) { for (int i = 0; i < 1000000; i++) x *= f; if (x > 1e100) x = 1; *steps += 1000000; }
    seed = x;
    return t;
}

int main() {
    int fails = 0;
    for (int sats : {0, 4}) {
        NavicGenConfig gc; gc.cn0Db = 46; gc.nSats = sats; gc.dopplerHz = 2800;
        NavicGenerator gen(gc);
        NavicReceiver rx; rx.configure(kNavicFs);
        std::vector<cf32> x(65536);
        double used = 0, secs = 0;
        // the first seconds find the satellites; then until there is enough processor time to compare
        while (secs < 3 || (used < 0.4 && secs < 14)) {
            gen.generate(x.data(), x.size());
            const double t0 = threadCpuSecs();
            rx.feed(x.data(), x.size());
            const double t = threadCpuSecs() - t0;
            secs += (double)x.size() / kNavicFs;
            used += t;
        }
        NavicTelemetry t; rx.telemetry(t, 0);
        uint64_t steps = 0;
        const double chain = chainSeconds(0.4, &steps);
        const double perSample = used / (secs * kNavicFs) / (chain / (double)steps);    // in products of the chain
        const double limit = sats ? 24 : 14;
        printf("%d satellites: %.4f of a core, %.1f products a sample (limit %.0f), %zu tracked\n", sats, used / secs, perSample, limit, t.sats.size());
        if (perSample > limit) { printf("FAIL: too expensive\n"); fails++; }
        if ((int)t.sats.size() != sats) { printf("FAIL: %zu tracked\n", t.sats.size()); fails++; }
    }
    printf(fails ? "FAILED %d\n" : "OK\n", fails);
    return fails ? 1 : 0;
}
