// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The rules of the level bar (app/ui/kit/level_logic.h): quick up and slower down at any frame rate, the held peak, the clip lamp, a
// filled part that never leaves the bar, zones that are never lost on a narrow one.
#include "../../app/ui/kit/level_logic.h"
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

static level::Follow run(level::Follow f, float target, float seconds, float fps, float peak = -1.f, bool clip = false) {
    const int n = (int)std::lround(seconds * fps);
    for (int i = 0; i < n; i++) f.step(target, peak, clip, 1.f / fps, true);
    return f;
}

int main() {
    level::Follow a;
    a.step(0.4f, -1.f, false, 0.016f, true);
    CHECK(a.v == 0.4f && a.peak == 0.4f, "the first frame stands on the value");
    const level::Follow up = run(a, 0.9f, 0.1f, 60), down = run(up, 0.4f, 0.1f, 60);
    CHECK(up.v > 0.87f, "up in a tenth of a second: %f", up.v);
    CHECK(down.v > 0.6f && down.v < up.v, "down is slower: %f", down.v);
    for (float fps : {30.f, 120.f}) CHECK(std::fabs(run(up, 0.4f, 0.2f, fps).v - run(up, 0.4f, 0.2f, 60).v) < 5e-3f, "the same fall at %g frames a second", fps);
    CHECK(run(up, 0.4f, 3.f, 60).v == 0.4f, "it lands on the value");
    // the peak: held a second, then it sinks and never goes below the bar
    CHECK(run(up, 0.2f, 1.0f, 60).peak == up.peak, "the peak is held");
    const level::Follow s = run(up, 0.2f, 1.6f, 60);
    CHECK(s.peak < up.peak && s.peak > 0.3f, "then it sinks: %f", s.peak);
    CHECK(run(up, 0.2f, 6.f, 60).peak == 0.2f, "to the bar and no further");
    CHECK(run(a, 0.4f, 0.1f, 60, 0.8f).peak == 0.8f, "a measured peak is shown above the bar");
    CHECK(run(run(a, 0.4f, 0.1f, 60, 0.8f), 0.4f, 6.f, 60, 0.6f).peak == 0.6f, "and it rests on the measured one");
    // the clip lamp
    const level::Follow c = run(a, 0.9f, 0.1f, 60, -1.f, true);
    CHECK(run(c, 0.4f, 1.5f, 60).clip > 0.f && run(c, 0.4f, 2.5f, 60).clip == 0.f, "the clip lamp burns two seconds");
    // Reduce motion: at once
    level::Follow r = up;
    r.step(0.1f, -1.f, false, 0.016f, false);
    CHECK(r.v == 0.1f && r.peak == 0.1f, "no movement: at the value, no old peak");
    // values that are none
    r.step(NAN, NAN, false, NAN, true);
    CHECK(std::isfinite(r.v) && std::isfinite(r.peak), "a lost value is an empty bar");
    r.step(7.f, -1.f, false, 0.016f, false);
    CHECK(r.v == 1.f, "full scale is the end");
    // the filled part: whole pixels and the covered part of the next one, never past the end
    for (float w = 4; w < 700; w += 1)
        for (float v : {0.f, 0.001f, 0.43f, 0.999f, 1.f, 3.f}) {
            const level::Fill l = level::fill(w, v);
            CHECK(l.whole == std::floor(l.whole) && l.part >= 0.f && l.part < 1.f, "whole pixels and a part: %g px at %g", w, v);
            CHECK(l.whole + l.part <= w && std::fabs(l.whole + l.part - w * level::clamp01(v)) < 1e-3f, "the filled part is the value: %g px at %g", w, v);
        }
    CHECK(level::fill(100.f, NAN).whole == 0.f, "a lost value is an empty bar");
    // zones: the whole bar takes the colour of the zone its value is in
    CHECK(level::zone(0.5f, 0.8f, 0.95f) == 0 && level::zone(0.8f, 0.8f, 0.95f) == 1 && level::zone(0.95f, 0.8f, 0.95f) == 2, "ok, warn, error");
    CHECK(level::zone(1.f, 1.f, 1.f) == 0, "no zones asked for");
    CHECK(level::edge(200.f, 0.8f, 3.f) == 160.f && level::edge(10.f, 0.99f, 3.f) == 7.f, "a narrow bar keeps its error zone");
    CHECK(level::edge(200.f, 1.f, 3.f) == 200.f, "no zone: past the end");
    std::printf(failures ? "level logic: %d failure(s)\n" : "level logic: ok\n", failures);
    return failures ? 1 : 0;
}
