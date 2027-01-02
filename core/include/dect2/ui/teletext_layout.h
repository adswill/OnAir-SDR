// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Teletext fullscreen layout computation (scaling, centering).
// Thin wrapper around the generic grid layout in layout.h.

#pragma once
#include "dect2/ui/layout.h"

namespace dect2 {

// Convenience: compute layout for teletext (40x25, 7:9 cells)
// This is a thin wrapper around computeGridLayout for teletext specifics.
inline GridLayout computeTeletextLayout(float availW, float availH) noexcept {
    return computeGridLayout(availW, availH, 40, 25, 7.f / 9.f, 0.02f, 6.f / (7.f / 9.f));
}

} // namespace dect2
