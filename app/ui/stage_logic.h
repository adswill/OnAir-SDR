// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The stage: a received picture (TV, analog TV, FPV video) above the spectrum and waterfall in the middle of the window, so that both are in
// view and the picture is large. How high it is, without ImGui, so tests/app/test_stage_logic.cpp can check it.
#pragma once
#include <algorithm>
#include <cmath>

namespace stage {

constexpr float kMinPicture = 160, kMinPlots = 230;   // points: below this a picture is a stamp, and the two plots lose their scales

// is there room for both? else the picture stays in the mode's own tab
inline bool fits(float availH, float gap, float ui) { return availH >= (kMinPicture + kMinPlots) * ui + gap; }

// the height of the picture's box. dragged: what the divider was left at, in points (0 = automatic: the whole width at the picture's shape,
// but at most 60 % of the height)
inline float height(float width, float availH, float gap, float aspect, float dragged, float ui) {
    const float lo = kMinPicture * ui, hi = std::max(lo, availH - gap - kMinPlots * ui);
    const float ar = std::isfinite(aspect) && aspect > 0.2f && aspect < 5.f ? aspect : 16.f / 9.f;
    const float want = dragged > 0 ? dragged * ui : std::min(width / ar, availH * 0.60f);
    return std::floor(std::clamp(want, lo, hi));
}

}   // namespace stage
