// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where the page of an HbbTV application goes, and when it has to make way. The page is a view of the system above everything ImGui draws, so
// it cannot be partly covered or cut off by a scrolled panel: then it is hidden. Plain numbers, no window code (tests/tv/test_hbbtv.cpp).
#pragma once
#include <algorithm>

namespace hbbtv {

struct Rect { float x = 0, y = 0, w = 0, h = 0; };

// The TV screen inside the box of the picture: the pages are made for a 16:9 screen, also over a 4:3 programme.
inline Rect screenIn(const Rect& box) {
    const float w = std::max(0.f, std::min(box.w, box.h * 16.f / 9.f)), h = w * 9.f / 16.f;
    return {box.x + (box.w - w) * 0.5f, box.y + (box.h - h) * 0.5f, w, h};
}

// The area two rectangles share; edges that only touch (within half a point) share none.
inline float shared(const Rect& a, const Rect& b) {
    const float w = std::min(a.x + a.w, b.x + b.w) - std::max(a.x, b.x), h = std::min(a.y + a.h, b.y + b.h) - std::max(a.y, b.y);
    return w > 0.5f && h > 0.5f ? w * h : 0.f;
}

// Nearly all of the screen lies in the part of its window that is on view (a few points of padding may be cut).
inline bool inView(const Rect& screen, const Rect& clip) { return screen.w >= 1 && screen.h >= 1 && shared(screen, clip) >= 0.95f * screen.w * screen.h; }

}  // namespace hbbtv
