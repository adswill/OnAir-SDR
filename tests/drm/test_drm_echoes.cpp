// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM receiver through strong echoes, fast fading and an AM carrier inside the channel: two transmitters at the same level almost a guard interval
// apart, a late echo 3 dB down, channel 5 of ES 201 980 annex B.1 (4 ms, 2 Hz), an echo past the guard interval and a broadcast carrier 17 dB below the signal. The levels leave 3 dB or more to the limit.
#include "../data/drm/testkit.h"
#include "../common/jobs.h"
#include <atomic>
#include <cstdio>
#include <string>
#include <vector>
using namespace drmtest;
using testjobs::jprintf;
static std::atomic<int> fails{0};
static testjobs::Jobs jobs;

// the signal plus itself, `delay` samples later, `gain` times as strong and `hz` off
static Gen withEcho(Gen g, double rate, size_t delay, float gain, double hz, double phase) {
    auto past = std::make_shared<std::vector<cf32>>(delay, cf32(0, 0));
    auto at = std::make_shared<double>(phase);
    return [=](cf32* out, size_t n) {
        g(out, n);
        std::vector<cf32> all(*past);
        all.insert(all.end(), out, out + n);
        const float norm = 1.f / std::sqrt(1.f + gain * gain);
        for (size_t i = 0; i < n; i++) {
            out[i] = (out[i] + gain * all[i] * std::polar(1.f, (float)*at)) * norm;
            *at = std::fmod(*at + 2 * M_PI * hz / rate, 2 * M_PI);
        }
        past->assign(all.end() - (ptrdiff_t)delay, all.end());
    };
}

static void go(const std::string& what, const Sig& s, double secs, double want, std::function<Gen(Gen)> wrap) {
    jobs.add([=] {
        RunOpt o; o.secs = secs;
        Gen g = synthGen(s, 192000);
        if (wrap) g = wrap(g);
        const Result r = runRx(g, 192000, o);
        const double share = (double)r.exact / ((secs - 6.0) / 0.4);
        jprintf("%-52s lock %5.1f s  exact %3llu bad %3llu  %3.0f%%  lost %llu\n", what.c_str(), r.lockSecs, (unsigned long long)r.exact, (unsigned long long)r.bad, 100 * share, (unsigned long long)r.lostLocks);
        if (share < want) { jprintf("FAIL: %s: %.0f %% of the frames, expected %.0f %%\n", what.c_str(), 100 * share, 100 * want); fails++; }
    });
}

int main() {
    const double rate = 192000;
    Sig s; s.snrDb = 26;
    for (double ph : {0.3, 1.7, 4.0}) {
        char b[80];
        snprintf(b, sizeof b, "equal transmitters 4.8 ms apart, phase %.1f", ph);
        go(b, s, 24, 0.9, [=](Gen g) { return withEcho(g, rate, (size_t)(rate * 0.0048), 1.f, 0.05, ph); });
        snprintf(b, sizeof b, "echo -3 dB at 4.8 ms, phase %.1f", ph);
        go(b, s, 24, 0.9, [=](Gen g) { return withEcho(g, rate, (size_t)(rate * 0.0048), 0.708f, 0.05, ph); });
    }
    Sig f = s; f.channel = 5;
    go("channel 5, 26 dB", f, 40, 0.9, nullptr);
    go("carrier -17 dB, 500 Hz off", s, 24, 0.9, [=](Gen g) { return withTone(g, rate, 500, -17); });
    go("carrier -20 dB on the first reference tone + 10 Hz", s, 24, 0.9, [=](Gen g) { return withTone(g, rate, 760, -20); });
    Sig q = s; q.qam16 = 1;             // past the guard interval of 5.3 ms
    go("16-QAM, echo -6 dB at 6.9 ms", q, 24, 0.9, [=](Gen g) { return withEcho(g, rate, (size_t)(rate * 0.00693), 0.5f, 0.05, 1.0); });
    Sig c = q; c.mode = 3; c.channel = 5;
    go("mode C 16-QAM, channel 5", c, 40, 0.9, nullptr);
    Sig d; d.mode = 4; d.qam16 = 1; d.snrDb = 14;
    go("mode D in noise, 14 dB", d, 24, 0.9, nullptr);
    jobs.run();
    if (fails) { jprintf("%d check(s) failed\n", fails.load()); return 1; }
    jprintf("OK\n");
    return 0;
}
