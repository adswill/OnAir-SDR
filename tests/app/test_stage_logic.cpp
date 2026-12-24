// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The picture above the spectrum (app/ui/stage_logic.h): it is as large as the width allows, never pushes the plots away, and stays in its tab when
// there is no room for both.
#include "../../app/ui/stage_logic.h"
#include <cmath>
#include <cstdio>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

int main() {
    using namespace stage;
    for (float ui : {1.f, 1.25f, 2.f})
        for (float h = 200 * ui; h < 1600 * ui; h += 37)
            for (float w = 420 * ui; w < 2400 * ui; w += 211)
                for (float drag : {0.f, 40.f, 300.f, 9000.f}) {
                    if (!fits(h, 4, ui)) continue;
                    const float p = height(w, h, 4, 16.f / 9.f, drag, ui);
                    CHECK(p >= kMinPicture * ui - 1, "the picture keeps its least height: %g of %g", p, h);
                    CHECK(h - 4 - p >= kMinPlots * ui - 1, "the plots keep theirs: %g of %g", p, h);
                }
    CHECK(!fits(300, 4, 1) && fits(700, 4, 1), "a low window keeps the picture in its tab");
    // a usual window: 1280 x 800 leaves about 576 x 680 in the middle. In the tab the picture was about 350 x 90
    const float p = height(576, 680, 4, 16.f / 9.f, 0, 1);
    CHECK(p == 324, "the whole width at 16:9: %g", p);
    CHECK(height(1400, 900, 4, 16.f / 9.f, 0, 1) == 540, "a wide window: 60 %% of the height at most");
    CHECK(height(576, 680, 4, NAN, 0, 1) == p && height(576, 680, 4, 0, 0, 1) == p, "no shape known yet: 16:9");
    CHECK(height(576, 680, 4, 4.f / 3.f, 250, 1) == 250, "the divider stays where it was put");
    std::printf(fails ? "stage: %d FAILED\n" : "stage: all passed\n", fails);
    return fails != 0;
}
