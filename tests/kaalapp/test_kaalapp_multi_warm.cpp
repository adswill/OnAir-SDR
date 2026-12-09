// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Warm stations across a retune (multi_rx): the table drops one station on request, a channelizer re-aimed with setOffset() keeps its phase
// (a carrier that moved by the same amount stays at 0 Hz), and MultiKaalDecoder::retuned() moves its centre so setCentreHz() does not clear.
#include "multi_rx.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <vector>

using namespace kaalapp;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

int main() {
    {   // table: drop reports the id through takeRemoved
        StationTable t;
        Detection d; d.offsetHz = 20e3; d.bwHz = 20e3; d.snrDb = 15;
        for (int i = 0; i < 3; i++) t.observe({d}, 144.8e6, 1.0 + i);
        CHECK(t.all().size() == 1, "one station");
        const int id = t.all().empty() ? -1 : t.all()[0].id;
        t.drop(id);
        CHECK(t.all().empty(), "dropped");
        const auto rem = t.takeRemoved();
        CHECK(rem.size() == 1 && rem[0] == id, "removed id reported");
    }
    {   // channelizer: a carrier at +50 kHz, then the offset is re-aimed while the carrier moves to +20 kHz without a phase jump: the output stays steady
        const double rate = 960e3, pi = 3.14159265358979323846;
        Channelizer c(rate, 4, 50e3);
        std::vector<dect2::cf32> x(48000), y;
        double ph = 0;
        for (size_t i = 0; i < x.size(); i++) {
            ph += 2 * pi * (i < 24000 ? 50e3 : 20e3) / rate;
            x[i] = dect2::cf32((float)std::cos(ph), (float)std::sin(ph));
        }
        c.process(x.data(), 24000, y);
        c.setOffset(20e3);
        c.process(x.data() + 24000, 24000, y);
        double maxDev = 0;
        for (size_t i = 400; i < y.size(); i++) maxDev = std::max(maxDev, (double)std::abs(std::arg(y[i] * std::conj(y[400]))));
        CHECK(c.offsetHz() == 20e3, "offset set");
        CHECK(maxDev < 0.5, "output stays a steady tone across setOffset (dev %.2f rad)", maxDev);
    }
    {   // decoder: retuned() moves the centre, then setCentreHz() with the new value changes nothing
        MultiKaalDecoder m;
        m.configure(960e3);
        m.setCentreHz(144.8e6);
        m.retuned(100e3);
        CHECK(std::fabs(m.centreHz() - 144.9e6) < 1.0, "centre moved by retuned (%.0f)", m.centreHz());
        m.setCentreHz(144.9e6);
        CHECK(std::fabs(m.centreHz() - 144.9e6) < 1.0, "same centre kept");
    }
    if (g_fail) { printf("%d failed\n", g_fail); return 1; }
    printf("ok\n");
    return 0;
}
