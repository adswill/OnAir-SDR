// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Passes window: the draggable bar between the top row (satellite list, map, next pass) and the pass list. The height is kept as a share of
// the space so it follows the window when that is resized.
#pragma once
#include <algorithm>
#include <cmath>

namespace passsplit {

constexpr float kDefaultMap = 0.56f, kDefaultNoMap = 0.40f;   // the share of the space for the top row until the user drags the bar

// The height of the top row. frac <= 0 means "not dragged yet": the default share. The row keeps at least minTop, and the pass list and the
// timeline below keep at least minBelow.
inline float topHeight(float frac, bool showMap, float avail, float minTop, float minBelow) {
    const float f = frac > 0 ? frac : (showMap ? kDefaultMap : kDefaultNoMap);
    float h = avail * f;
    const float hi = std::max(minTop, avail - minBelow);
    return std::floor(std::min(std::max(h, minTop), hi));
}

// The share for a dragged height, clamped so a later, smaller window still keeps both parts visible.
inline float fracFor(float topH, float avail) {
    if (avail <= 1) return 0;
    return std::min(0.85f, std::max(0.15f, topH / avail));
}

}  // namespace passsplit
