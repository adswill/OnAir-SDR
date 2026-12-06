// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM receiver robustness (5.2): the fixes for oscillator phase noise, a strong AM-like neighbour, impulse noise, mode A against B in the ITU channels
// and the lock at the threshold SNR. The default run is one fast case (phase noise); --full runs the rest (registered as drm_robust_full, slow tier).
#include "../data/drm/testkit.h"
#include "../common/jobs.h"
#include <atomic>
#include <cstdio>
#include <cstring>
#include <string>
using namespace drmtest;
using testjobs::jprintf;
static std::atomic<int> fails{0};
static testjobs::Jobs jobs;
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

// audio super frames expected from a run of `secs` seconds that has locked after 6 s (long interleaver)
static double share(const Result& r, double secs) { return (double)r.exact / std::max(1.0, (secs - 6.0) / 0.4); }

static Result go(const char* what, const Sig& s, double rate, double secs, std::function<Gen(Gen)> wrap = nullptr) {
    RunOpt o; o.secs = secs;
    Gen g = synthGen(s, rate);
    if (wrap) g = wrap(g);
    const Result r = runRx(g, rate, o);
    jprintf("%-44s mode %c lock %5.1f s  exact %3llu bad %3llu (%3.0f%%)  lost %llu  SNR %5.1f\n", what, r.tel.modeName, r.lockSecs, (unsigned long long)r.exact,
            (unsigned long long)r.bad, 100.0 * share(r, secs), (unsigned long long)r.lostLocks, r.tel.snrDb);
    return r;
}

// an AM-like neighbour: a carrier at offsetHz, dbAbove dB over the signal, modulated 50 % by two tones (1 and 3 kHz, so the sidebands reach 3 kHz each side)
static Gen withAmNeighbour(Gen g, double rate, double offsetHz, double dbAbove) {
    const float a = (float)(0.2 * std::pow(10.0, dbAbove / 20.0));
    auto n = std::make_shared<uint64_t>(0);
    return [g, a, n, rate, offsetHz](cf32* o, size_t cnt) {
        g(o, cnt);
        for (size_t i = 0; i < cnt; i++, (*n)++) {
            const double t = (double)*n / rate;
            const double m = 1.0 + 0.25 * std::sin(2 * M_PI * 1000 * t) + 0.25 * std::sin(2 * M_PI * 3000 * t);
            o[i] += a * (float)m * cf32(std::polar(1.0, std::fmod(2 * M_PI * offsetHz * t, 2 * M_PI)));
        }
    };
}

static void fastCases() {
    jobs.add([] {
        Sig s; s.mode = 2; s.snrDb = 28;                    // B 10 kHz 64-QAM
        const double secs = 25;
        const Result r = go("B 64-QAM, phase noise 1 Hz linewidth, 28 dB", s, 192000, secs, [](Gen g) { return withPhaseNoise(g, 192000, 1.0); });
        CHECK(r.lockSecs > 0, "phase noise 1 Hz: no lock");
        CHECK(share(r, secs) >= 0.7, "phase noise 1 Hz: only %.0f%% of the audio frames exact", 100.0 * share(r, secs));
        CHECK(r.lostLocks <= 1, "phase noise 1 Hz: lost the lock %llu times", (unsigned long long)r.lostLocks);
    });
}

static void fullCases() {
    // an AM-like neighbour 10 kHz away, 10 dB stronger
    jobs.add([] {
        Sig s; s.mode = 2; s.qam16 = 1; s.snrDb = 30;
        const double secs = 30;
        const Result r = go("B 16-QAM, AM neighbour +10 kHz, +10 dB", s, 192000, secs, [](Gen g) { return withAmNeighbour(g, 192000, 10000, 10); });
        CHECK(r.lockSecs > 0, "AM neighbour: no lock");
        CHECK(share(r, secs) >= 0.6, "AM neighbour: only %.0f%% of the audio frames exact", 100.0 * share(r, secs));
    });
    // impulse noise: sparse strong pulses at several levels
    struct Imp { const char* name; size_t period, len; double level; double minShare; };
    const Imp imps[] = {
        {"impulses 1 ms / 0.7 s, rms x3", 134400, 192, 3, 0.8},
        {"impulses 1 ms / 0.7 s, rms x10", 134400, 192, 10, 0.7},
        {"impulses 0.1 ms / 0.1 s, rms x30", 19200, 20, 30, 0.7},
        {"impulses 0.05 ms / 0.7 s, rms x100", 134400, 10, 100, 0.7},
    };
    for (const Imp& im : imps) jobs.add([im] {
        Sig s; s.mode = 2; s.qam16 = 1; s.snrDb = 24;
        const double secs = 30;
        const Result r = go(im.name, s, 192000, secs, [&](Gen g) { return withImpulses(g, im.period, im.len, 0.2 * im.level, 3); });
        CHECK(r.lockSecs > 0, "%s: no lock", im.name);
        CHECK(share(r, secs) >= im.minShare, "%s: only %.0f%% of the audio frames exact (need %.0f%%)", im.name, 100.0 * share(r, secs), 100.0 * im.minShare);
    });
    // mode A against B in the ITU channels 4 to 6: the detected mode must be the transmitted one
    for (int ch = 4; ch <= 6; ch++) for (int mode : {1, 2}) jobs.add([ch, mode] {
        Sig s; s.mode = mode; s.qam16 = 1; s.channel = ch; s.snrDb = 26;
        char b[80]; snprintf(b, sizeof b, "%c 16-QAM ITU channel %d, 26 dB", mode == 1 ? 'A' : 'B', ch);
        const Result r = go(b, s, 192000, 30);
        if (mode == 2 || ch == 4) CHECK(r.lockSecs > 0, "%s: no lock", b);   // mode A in the deep fades of channels 5 and 6 may fail to lock, but must not be taken for B
        CHECK(r.tel.modeName == (mode == 1 ? 'A' : 'B'), "%s: detected mode %c", b, r.tel.modeName);
    });
    // the lock at the threshold SNR: it must come, and not cycle through lock and mirror again and again
    for (int qam16 : {0, 1}) jobs.add([qam16] {
        Sig s; s.mode = 2; s.qam16 = qam16; s.snrDb = qam16 ? 12 : 17;
        char b[80]; snprintf(b, sizeof b, "B %s-QAM at the threshold SNR %.0f dB", qam16 ? "16" : "64", s.snrDb);
        const Result r = go(b, s, 192000, 40);
        CHECK(r.lockSecs > 0 && r.lockSecs < 20, "%s: lock after %.1f s", b, r.lockSecs);
        CHECK(r.lostLocks <= 2, "%s: the lock was lost %llu times (mirror cycling)", b, (unsigned long long)r.lostLocks);
    });
}

int main(int argc, char** argv) {
    const bool full = argc > 1 && !strcmp(argv[1], "--full");
    if (full) fullCases(); else fastCases();
    jobs.run();
    if (fails) { jprintf("%d check(s) failed\n", fails.load()); return 1; }
    jprintf("OK\n");
    return 0;
}
