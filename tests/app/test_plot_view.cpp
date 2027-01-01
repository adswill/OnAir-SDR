// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each receiver keeps its own zoom (app/gfx/plot_view.h): two spectra drawn in turn must not reset or move each other.
#include "../../app/gfx/plot_view.h"
#include <cmath>
#include <cstdio>
static int fails = 0;
static void check(bool ok, const char* w) { if (!ok) { printf("FAIL: %s\n", w); fails++; } }
static bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

int main() {
    for (const double fs2 : {2.4, 10.0}) {   // a different sample rate, and the same one
        plotview::View &a = plotview::of(1), &b = plotview::of(2);
        a = {}; b = {};
        a.followBand(100, 10, 100); b.followBand(100, fs2, 100);
        a.lo = 99.5; a.hi = 100.5;   // the user zooms receiver 1
        for (int frame = 0; frame < 3; frame++) { a.followBand(100, 10, 100); b.followBand(100, fs2, 100); }
        check(near(a.lo, 99.5) && near(a.hi, 100.5), "receiver 1 keeps its zoom");
        check(near(b.lo, 100 - fs2 / 2) && near(b.hi, 100 + fs2 / 2), "receiver 2 is not moved by it");
    }
    plotview::View v;
    v.followBand(100, 10, 100); v.lo = 99; v.hi = 101;
    v.followBand(103, 10, 100.5);   // a retune keeps the zoom where the channel is still in view
    check(near(v.lo, 99) && near(v.hi, 101), "retune keeps the view");
    if (!fails) printf("ok\n");
    return fails ? 1 : 0;
}
