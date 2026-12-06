// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Passes window's draggable bar between the top row and the pass list (app/panels/passes_split_logic.h).
#include "../../app/panels/passes_split_logic.h"
#include <cmath>
#include <cstdio>

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

int main() {
    using namespace passsplit;
    CHECK(topHeight(0, true, 600, 220, 160) == 336, "default with the map is 56%%");
    CHECK(topHeight(0, false, 600, 220, 160) == 240, "default without the map is 40%%");
    CHECK(topHeight(0.7f, true, 600, 220, 160) == 420, "a dragged share is used");
    CHECK(topHeight(0.15f, true, 600, 220, 160) == 220, "the row keeps its minimum");
    CHECK(topHeight(0.85f, true, 600, 220, 160) == 440, "the list keeps its minimum");
    CHECK(topHeight(0.5f, true, 300, 220, 160) == 220, "a tiny window keeps the row minimum, no negative range");
    CHECK(fracFor(300, 600) == 0.5f, "share of a height");
    CHECK(fracFor(10, 600) == 0.15f && fracFor(590, 600) == 0.85f, "share is clamped");
    CHECK(fracFor(100, 0) == 0, "no space gives the default");
    std::printf(failures ? "%d failures\n" : "passes_split: all ok\n", failures);
    return failures ? 1 : 0;
}
