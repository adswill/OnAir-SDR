// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The even motion of the waterfall's fast rows (CW): they come several at a time, as often as the radio hands over a block of samples, and
// the picture must still slide in even steps at 60 frames a second, never backwards, with no gap at its bottom.
#include "../../app/gfx/waterfall.h"
#include <cstdio>
#include <random>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

int main() {
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(-0.4, 0.4);
    struct Blocks { const char* name; double sec; bool jitter; };
    const Blocks blocks[] = {
        {"a block every 6.5 ms", 0.0065, false},
        {"a block every 1/30 s", 1.0 / 30, false},
        {"a block every 1/30 s, +-40 %", 1.0 / 30, true},
        {"a block every 54.6 ms", 0.0546, false},   // an RTL-SDR at 2.4 Msps
    };
    for (const float rate : {50.f, 60.f, 100.f, 200.f, 500.f}) for (const Blocks& b : blocks) {
        Waterfall wf;
        wf.setRate(rate);
        const double frame = 1.0 / 60, even = frame * rate, settle = 40, end = 240;
        const int spare = Waterfall::H - wf.shownRows();
        double prev = 0, worst = 0, minStep = 1e9, lo = 1e9, hi = -1e9, late = b.jitter ? u(rng) : 0;
        long long block = 0;
        for (int f = 1; f * frame < end; f++) {
            const double now = f * frame;
            bool any = false;
            while (((double)(block + 1) + late) * b.sec <= now) { block++; late = b.jitter ? u(rng) : 0; any = true; }
            if (any) {
                const long long r = (long long)std::floor((double)block * b.sec * rate + 1e-9);
                if (r > wf.rows) { wf.rows = r; wf.filled = (int)std::min<long long>(Waterfall::H, r); wf.pushT = now; }
            }
            const double fr = wf.slidNow(now), pos = (double)wf.rows + fr;
            if (now > settle) {
                worst = std::max(worst, std::fabs((pos - prev) / even - 1)); minStep = std::min(minStep, pos - prev);
                lo = std::min(lo, fr); hi = std::max(hi, fr);
            }
            prev = pos;
        }
        std::printf("%3.0f rows a second, %-30s worst step %5.1f %%, newest row %6.2f..%.2f, spare %d\n", rate, b.name, 100 * worst, lo, hi, spare);
        CHECK(worst <= 0.15, "%g rows a second, %s: a step is %.1f %% off even", rate, b.name, 100 * worst);
        CHECK(minStep >= 0, "%g rows a second, %s: moved backwards by %.2f rows", rate, b.name, -minStep);
        CHECK(hi <= 1 + 1e-9, "%g rows a second, %s: %.2f rows past the newest", rate, b.name, hi);
        CHECK(-lo <= spare, "%g rows a second, %s: a gap of %.2f rows at the bottom", rate, b.name, -lo - spare);
    }
    {
        Waterfall wf;
        CHECK(wf.shownRows() == Waterfall::H, "ordinary rows: the whole history is shown");
        wf.setRate(10); CHECK(wf.shownRows() == Waterfall::H, "slow rows: the whole history is shown");
        wf.setRate(100); wf.rows = 100; wf.filled = 100; wf.pushT = 1; wf.slidNow(1);
        wf.paused = true; CHECK(wf.slidNow(1.02) == 0, "paused: every row that came is in the picture");
        wf.paused = false; wf.slidNow(1.04);
        wf.setRate(500); wf.rows += 200; wf.slidNow(1.05);
        CHECK(std::fabs(wf.scroll.line - (double)wf.rows) < 1e-9, "another rate starts the motion again");
    }
    std::printf(failures ? "fast rows: %d failure(s)\n" : "fast rows: ok\n", failures);
    return failures ? 1 : 0;
}
