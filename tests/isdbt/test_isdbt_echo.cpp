// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISDB-T under strong echoes: two equal paths, paths that arrive before the strongest one, a moving echo, the longest guard interval. The
// window used to follow the peak of the cyclic-prefix correlation, and none of these decoded at any signal strength.
#include "dect2/isdbt/isdbt_gen.h"
#include "dect2/isdbt/isdbt_rx.h"
#include "../common/echo.h"
#include <cstdio>
using namespace dect2; using namespace dect2::isdbt;

int main() {
    int fails = 0;
    struct Case { const char* name; int mode, guard, mod, rate, frames; std::vector<echo::Path> paths; double cn; };
    const int g8 = 1024;   // mode 3, guard interval 1/8
    const Case cases[] = {
        {"no echo", 3, kGi8, k64Qam, kR34, 6, {}, 19},
        {"equal echo at 0.47 of the guard interval", 3, kGi8, k64Qam, kR34, 6, {{g8 * 47 / 100, 0, 0}}, 24},
        {"equal echo at 0.9", 3, kGi8, k64Qam, kR34, 6, {{g8 * 9 / 10, 0, 0}}, 24},
        {"-6 dB path half a guard interval early", 3, kGi8, k64Qam, kR34, 6, {{-g8 / 2, -6, 0}}, 24},
        {"equal echo turning at 10 Hz", 3, kGi8, k64Qam, kR34, 6, {{g8 * 47 / 100, 0, 10}}, 25},
        {"mode 2, guard 1/4, equal echo at 0.93", 2, kGi4, kQpsk, kR12, 10, {{952, 0, 0}}, 10},
    };
    for (const Case& c : cases) {
        Params p; p.mode = c.mode; p.guard = c.guard; p.layer[0].segments = 13; p.layer[0].mod = c.mod; p.layer[0].rate = c.rate;
        Generator gen(p, countingSource(5), 1); std::vector<cf32> x, f;
        for (int i = 0; i < c.frames; i++) { gen.nextFrame(f); x.insert(x.end(), f.begin(), f.end()); }
        const std::vector<cf32> y = echo::apply(x, c.paths, kSampleRate, c.cn);
        IsdbtReceiver rx; rx.configure(kSampleRate);
        long good = 0, bad = 0; size_t fed = 0; const size_t from = y.size() * 7 / 10;   // (the search and the first frame are not counted)
        rx.setPacketCallback([&](const uint8_t* q, size_t n, double) {
            if (fed < from) return;
            for (size_t i = 0; i < n; i++) (!(q[i * 188 + 1] & 0x80) && checkCountingPacket(q + i * 188) ? good : bad)++;
        });
        while (fed < y.size()) { const size_t n = std::min<size_t>(40000, y.size() - fed); rx.feed(&y[fed], n); fed += n; }
        const bool ok = bad == 0 && good >= packetsPerFrame(p.mode, p.layer[0]) / 2;
        std::printf("%s  %s: %ld good, %ld bad packets\n", ok ? "ok  " : "FAIL", c.name, good, bad); fails += !ok;
    }
    std::printf(fails ? "isdbt_echo: %d FAILED\n" : "isdbt_echo: all passed\n", fails);
    return fails ? 1 : 0;
}
