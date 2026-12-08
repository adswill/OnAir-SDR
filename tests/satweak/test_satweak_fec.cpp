// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Error-corrected satellite links at weak signals: good frames against Es/N0 with tuning offset, Doppler drift and symbol clock error
// (docs/SAT-WEAK-5.2-FEC.md). Default: one point a link with a floor on the good frames. ONAIR_SATWEAK_BENCH=1: the sweep.
#include "dect2/fy3/fy3_gen.h"
#include "dect2/fy3/fy3_rx.h"
#include "dect2/fy3/fy3_tel.h"
#include "dect2/goes/goes_gen.h"
#include "dect2/goes/goes_rx.h"
#include "dect2/goes/goes_tel.h"
#include "dect2/hrpt/hrpt_gen.h"
#include "dect2/hrpt/hrpt_rx.h"
#include "dect2/hrpt/hrpt_tel.h"
#include "dect2/meteor/meteor_gen.h"
#include "dect2/meteor/meteor_rx.h"
#include "dect2/meteor/meteor_tel.h"
#include <cstdio>
#include <cstdlib>
#include <vector>
using namespace dect2;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

struct Res { unsigned long long ok = 0, bad = 0; double cpu = 0; };

template <class Tel, class Gen, class Rx> static Res play(Gen& gen, Rx& rx, double rate, double secs) {
    std::vector<cf32> buf(65536);
    Tel t;
    uint64_t seq = 0;
    Res r;
    for (double done = 0; done < secs * rate; done += (double)buf.size()) {
        gen.generate(buf.data(), buf.size());
        const double t0 = processCpuSecs();
        rx.feed(buf.data(), buf.size());
        r.cpu += processCpuSecs() - t0;
        if (rx.telemetry(t, seq)) { seq = t.seq; r.ok = t.blocksOk; r.bad = t.blocksBad; }
    }
    r.cpu /= secs;
    return r;
}

static Res metop(double snr, double secs, uint32_t seed) {
    HrptGenConfig g;
    g.rate = 6e6; g.variant = 1; g.snrDb = snr; g.cfoHz = -35e3; g.clockPpm = 30; g.driftHzPerS = -400; g.phaseDeg = 30; g.lines = 400; g.seed = seed;
    HrptGenerator gen(g);
    HrptReceiver rx;
    rx.configure(g.rate); rx.setVariant(1);
    return play<HrptTelemetry>(gen, rx, g.rate, secs);
}
static Res fy3Ahrpt(double snr, double secs, uint32_t seed) {
    Fy3GenConfig g;
    g.rate = 6e6; g.product = 0; g.symbolRate = 2.6e6; g.snrDb = snr; g.cfoHz = 25e3; g.clockPpm = 30; g.driftHzPerS = -400; g.phaseDeg = 70; g.seed = seed;
    Fy3Generator gen(g);
    Fy3Receiver rx(0);
    rx.configure(g.rate);
    return play<Fy3Telemetry>(gen, rx, g.rate, secs);
}
static Res goesHrit(double snr, double secs, uint32_t seed) {
    GoesGenConfig g;
    g.rate = 2.4e6; g.snrDb = snr; g.cfoHz = 12e3; g.sroPpm = 30; g.nrzm = true; g.seed = seed;
    GoesGenerator gen(g);
    GoesReceiver rx;
    rx.configure(g.rate);
    return play<GoesTelemetry>(gen, rx, g.rate, secs);
}
static Res meteorLrpt(double snr, double secs, uint32_t seed) {
    MeteorGenConfig g;
    g.rate = 288e3; g.modulation = 1; g.snrDb = snr; g.cfoHz = 3e3; g.cfoDriftHzPerSec = -40; g.clockPpm = 30; g.seed = seed;
    MeteorGenerator gen(g);
    MeteorReceiver rx;
    rx.configure(g.rate);
    return play<MeteorTelemetry>(gen, rx, g.rate, secs);
}

struct Link { const char* name; Res (*run)(double, double, uint32_t); double lo, hi, secs, at; unsigned long long floor; };

int main() {
    // floor: good frames at the point `at`; without the retries of satweak_fec.h it gives fewer (docs/SAT-WEAK-5.2-FEC.md)
    const Link links[] = {
        {"metop", metop, 2.5, 6.0, 2.0, 4.5, 1},
        {"fy3", fy3Ahrpt, 2.5, 6.0, 2.0, 5.5, 1},
        {"goes", goesHrit, -3.5, -1.0, 8.0, -2.25, 1},
        {"meteor", meteorLrpt, 0.5, 3.0, 20.0, 1.75, 1},
    };
    const bool bench = getenv("ONAIR_SATWEAK_BENCH") != nullptr;
    for (const Link& l : links) {
        if (bench) {
            for (double snr = l.lo; snr <= l.hi + 1e-9; snr += 0.25) {
                Res sum;
                for (uint32_t seed = 1; seed <= 3; seed++) { const Res r = l.run(snr, l.secs, seed); sum.ok += r.ok; sum.bad += r.bad; sum.cpu += r.cpu / 3; }
                printf("BENCH %s %.2f ok %llu bad %llu cpu %.2f\n", l.name, snr, sum.ok, sum.bad, sum.cpu);
                fflush(stdout);
            }
        } else {
            const Res r = l.run(l.at, l.secs, 1);
            printf("  %s at %.2f dB: %llu ok, %llu bad, %.2f CPU\n", l.name, l.at, r.ok, r.bad, r.cpu);
            CHECK(r.ok >= l.floor, "%s at %.2f dB: %llu good frames, floor %llu", l.name, l.at, r.ok, l.floor);
        }
    }
    printf(fails ? "satweak fec: %d FAILED\n" : "satweak fec: all passed\n", fails);
    return fails ? 1 : 0;
}
