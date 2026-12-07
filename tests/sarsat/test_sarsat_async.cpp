// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #771: the COSPAS-SARSAT burst search took 60-200 ms inside feed(), on the thread that feeds the waterfall and the audio, so every burst froze
// both (the stutter). With setAsyncSearch(true) (what the engine sets) no feed() may take long, and every beacon of the test signal must still be
// decoded with its exact hex ID, at the rates RTL-SDR and SDRplay radios run, narrow and with the whole-capture search.
#include "dect2/sarsat/sarsat_gen.h"
#include "dect2/sarsat/sarsat_rx.h"
#include "dect2/sarsat/sarsat_tel.h"
#include <algorithm>
#include <chrono>
#include <ctime>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#endif
using namespace dect2;
#include "../common/test_util.h"

// CPU time of this thread in ms, not wall time: a busy CI runner can park the thread for 100 ms in the middle of a feed, which says nothing about
// the code. Windows thread times step by 15.6 ms, too coarse for a 40 ms limit, so there the thread's cycle count is used, scaled by a spin.
static double threadMs() {
#ifdef _WIN32
    const auto cycles = [] { ULONG64 c = 0; QueryThreadCycleTime(GetCurrentThread(), &c); return (double)c; };
    static const double perMs = [&] {
        double best = 0;   // a preempted spin counts fewer cycles per ms: take the highest of several
        for (int i = 0; i < 5; i++) {
            const auto w0 = std::chrono::steady_clock::now();
            const double c0 = cycles();
            double ms = 0;
            while (ms < 20) ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
            best = std::max(best, (cycles() - c0) / ms);
        }
        return best;
    }();
    return cycles() / perMs;
#else
    timespec ts{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec * 1e-6;
#endif
}

static void run(double rate, bool wide, bool async, double& worstMs, long& worstAt, std::set<std::string>& ids) {
    SarsatReceiver rx;
    rx.configure(rate);
    rx.setWideSearch(wide);
    rx.setAsyncSearch(async);
    rx.setSignalOffset(-sarsatTuning().tuneOffsetHz);
    SynthConfig cfg;
    cfg.snrDb = 20;
    auto syn = makeSarsatSynth(cfg, rate);
    std::vector<cf32> buf(16384);
    SarsatTelemetry t;
    uint64_t seq = 0;
    worstMs = 0;
    worstAt = -1;
    long call = 0;
    const bool unpaced = std::getenv("SARSAT_UNPACED") != nullptr;
    auto pump = [&](bool gen) {
        if (gen) syn->generate(buf.data(), buf.size()); else std::fill(buf.begin(), buf.end(), cf32(0, 0));
        const double t0 = threadMs();
        rx.feed(buf.data(), buf.size());
        const double ms = threadMs() - t0;
        // the first calls set up buffers and FFT plans; the search runs over and over, so a search inside feed() still shows up later
        if (ms > 20.0) printf("  rate %.0f wide %d: feed call %ld took %.1f ms\n", rate, wide ? 1 : 0, call, ms);
        if (call++ >= 4 && ms > worstMs) { worstMs = ms; worstAt = call - 1; }
        SarsatTelemetry n;
        if (rx.telemetry(n, seq)) { seq = n.seq; t = n; }
        // The signal is fed far faster than a radio delivers it, so a slow runner would drop searches. Waiting here, outside the timed call, makes
        // the beacon count independent of the runner. SARSAT_UNPACED=1 turns the wait off, to see the drops.
        if (!unpaced) while (rx.searchBusy()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    for (double d = 0; d < 40.0 * rate; d += (double)buf.size()) pump(true);
    for (int k = 0; k < 40; k++) { std::this_thread::sleep_for(std::chrono::milliseconds(50)); pump(false); }   // the last results of the worker
    printf("rate %.0f wide %d: %llu searches dropped%s\n", rate, wide ? 1 : 0, (unsigned long long)rx.searchesDropped(), unpaced ? " (unpaced)" : "");
    for (const SarsatEntry& e : t.log) ids.insert(e.b.hexId);
}

int main() {
    for (double rate : {256000.0, 2048000.0}) {
        for (bool wide : {false, true}) {
            double worst = 0;
            long at = -1;
            std::set<std::string> ids;
            run(rate, wide, true, worst, at, ids);
            size_t want = 0;
            std::set<std::string> known;
            for (const sarsat::Spec& w : sarsat::testBeacons()) { std::vector<uint8_t> b = sarsat::encode(w); sarsat::Beacon r; sarsat::decode(b, r); known.insert(r.hexId); }
            for (const auto& i : ids) want += known.count(i);
            printf("rate %.0f wide %d: longest feed %.1f ms (call %ld), %zu beacons\n", rate, wide ? 1 : 0, worst, at, want);
            CHECK(worst < 40.0, "rate %.0f wide %d: feed call %ld took %.1f ms (the search must not run in feed())", rate, wide ? 1 : 0, at, worst);
            CHECK(want >= 3, "rate %.0f wide %d: only %zu test beacons decoded", rate, wide ? 1 : 0, want);
        }
    }
    return testSummary("sarsat_async");
}
