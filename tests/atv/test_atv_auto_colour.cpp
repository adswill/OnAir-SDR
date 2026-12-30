// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, the colour without any setting: every rate, pre-emphasised FM video, SECAM and noise give the colours of a clean picture.
#include "dect2/atv/atv_testkit.h"
#include <cstdio>
using namespace dect2;
using namespace dect2::atvkit;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static bool bars(const AtvGenConfig& g, double secs, double out[8][3], int emphasis = 0) {
    Options o; bool told = false;
    if (g.fmVideo) o.onTime = [&](AtvReceiver& rx, double) { if (!told) { rx.setModulation(1); rx.setFmEmphasis(emphasis); told = true; } };
    const Run r = run(g, secs, o);
    if (!r.frame) return false;
    AtvFormat f; atvMakeFormat(g.sys, g.colour, f);
    AtvCard card(f);
    barColours(*r.frame, card, out);
    return true;
}
int main() {
    struct Case { const char* name; int sys, col; double rate, cnr, secs; bool fm, emph; double most; };
    const Case cases[] = {
        {"PAL at 8 Msps", kAtvG, kAtvPal, 8e6, 40, 1.2, false, false, 8},
        {"NTSC at 9 Msps", kAtvM, kAtvNtsc, 9e6, 40, 1.2, false, false, 8},
        {"PAL at 16 dB", kAtvG, kAtvPal, 10e6, 16, 2, false, false, 24},
        {"SECAM L", kAtvL, kAtvSecam, 10e6, 40, 2, false, false, 8},
        {"FM video, PAL, pre-emphasis", kAtvG, kAtvPal, 20e6, 40, 1.5, true, true, 8},
        {"FM video, NTSC, pre-emphasis", kAtvM, kAtvNtsc, 20e6, 40, 1.5, true, true, 8},
        {"PAL at 10 Msps (worked before)", kAtvG, kAtvPal, 10e6, 40, 1.2, false, false, 5},
    };
    double b[8][3];
    for (const Case& c : cases) {
        AtvGenConfig g; g.sys = c.sys; g.colour = c.col; g.rate = c.rate; g.cnrDb = c.cnr; g.fmVideo = c.fm; g.fmEmphasis = c.emph;
        double e = 255;
        if (bars(g, c.secs, b)) { e = 0; for (int i = 0; i < 8; i++) { float w[3]; atvEbuBar(i, w); for (int k = 0; k < 3; k++) e += std::fabs(b[i][k] - w[k]) * 255 / 24; } }
        printf("%-34s colour error %5.1f of 255\n", c.name, e);
        CHECK(e < c.most, "%s: the bars are %.1f off, want less than %.0f", c.name, e, c.most);
    }
    {   // "None" stays none: the pre-emphasis is left in the picture although the receiver can see it
        AtvGenConfig g; g.sys = kAtvG; g.colour = kAtvPal; g.rate = 20e6; g.cnrDb = 40; g.fmVideo = true; g.fmEmphasis = true;
        double none[8][3], given[8][3];
        const bool ok = bars(g, 1.5, none, 3) && bars(g, 1.5, given, 1);
        double d = 0;
        for (int i = 0; ok && i < 8; i++) for (int k = 0; k < 3; k++) d += std::fabs(none[i][k] - given[i][k]) * 255 / 24;
        printf("%-34s %5.1f of 255 from the corrected picture\n", "pre-emphasis set to none", d);
        CHECK(ok && d > 10, "pre-emphasis set to none was corrected anyway (%.1f)", d);
    }
    printf(fails ? "%d checks failed\n" : "all good\n", fails);
    return fails != 0;
}
