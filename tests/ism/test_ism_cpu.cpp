// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The cost of traffic in the ISM sensors receiver. Sensors at 433 MHz raise hundreds of narrow peaks a second in the spectrum of the Sigfox
// search, and every one was demodulated sample by sample: with traffic the receiver cost more than five times what it costs on noise.
// Both are measured here against a chain of ten products for every sample in the same program, so the speed of the machine does not matter. (Against
// each other they say little: whatever makes noise cheaper would look like dearer traffic.)
#include "dect2/ism/ism_gen.h"
#include "dect2/ism/ism_proto.h"
#include "dect2/ism/ism_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cstdio>
using namespace dect2;

static double cost(bool traffic, int& readings) {   // CPU seconds of all threads per second of signal, the best of three
    constexpr double kRate = 2e6, kDial = -250e3, kSec = 5.4;
    IsmGenConfig c;
    c.rate = kRate; c.dialOffsetHz = kDial; c.snrDb = 30; c.seed = 11;
    if (traffic) c.devs = ismTestScene(0);
    IsmGenerator g(c);
    std::vector<cf32> x((size_t)(kSec * kRate));
    g.generate(x.data(), x.size());
    double best = 1e9;
    for (int rep = 0; rep < 3; rep++) {
        IsmReceiver rx;   // no centre frequency: the Sigfox search runs, as for a file
        rx.configure(kRate);
        rx.setSignalOffset(kDial);
        readings = 0;
        rx.setReadingTap([&](const IsmReading&, double) { readings++; });
        const double t0 = processCpuSecs();
        for (size_t i = 0; i < x.size(); i += 16384) rx.feed(x.data() + i, std::min<size_t>(16384, x.size() - i));
        rx.flush();
        best = std::min(best, processCpuSecs() - t0);
    }
    return best / kSec;
}

static double chain() {   // CPU seconds per second of signal: ten turns of a phasor for every sample. Each needs the one before, so no compiler gets it done faster than another
    volatile float sink = 0;
    double best = 1e9;
    for (int rep = 0; rep < 3; rep++) {
        const double t0 = threadCpuSecs();
        double t = 0;
        int k = 0;
        do {   // long enough for the steps of 16 ms in which Windows counts
            float re = 1, im = 0;
            for (int i = 0; i < 20000000; i++) { const float a = re * 0.8f - im * 0.6f, b = re * 0.6f + im * 0.8f; re = a; im = b; }
            sink = re + im; k++;
        } while ((t = threadCpuSecs() - t0) < 0.4);
        best = std::min(best, t / k);
    }
    (void)sink;
    return best;
}

int main() {
    int heard = 0, none = 0;
    const double noise = cost(false, none), traffic = cost(true, heard);
    const double ref = chain();
    printf("  noise %.3f of a core, traffic %.3f, the chain %.3f: %.2f and %.2f of it; %d readings\n", noise, traffic, ref, noise / ref, traffic / ref, heard);
    CHECK(heard >= 14, "%d readings", heard);
    CHECK(none == 0, "%d readings on noise", none);
    CHECK(traffic < 6.0 * ref, "traffic costs %.2f of the chain", traffic / ref);
    printf(fails ? "ism cpu: %d FAILED\n" : "ism cpu: all passed\n", fails);
    return fails ? 1 : 0;
}
