// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Generic layout computation for scaling/centering content in a display area.
// Supports images, video, grids, teletext, etc. with configurable aspect ratios.

#pragma once
#include <cstddef>

namespace dect2 {

struct LayoutResult {
    float cw, ch;       // cell/unit width, height
    float ox, oy;       // origin (top-left of content)
    float contentW, contentH; // total content size
    bool fits;          // whether content fits in available area
};

// Layout for a simple image/video with given aspect ratio (width/height)
struct ImageLayout {
    float scale;        // uniform scale factor
    float w, h;         // displayed width, height
    float x, y;         // top-left position
    bool fits;
};

// Compute layout for an image/video with given aspect ratio (width/height).
// - availW, availH: available display area
// - aspect: content aspect ratio (width/height, e.g. 16/9 = 1.777...)
// - margin: fraction of available space to leave as margin (0.02 = 2%)
// - minScale: minimum scale factor (0 = no minimum)
// Returns layout with scale, displayed size, position, and fit status.
ImageLayout computeImageLayout(float availW, float availH, float aspect,
                               float margin = 0.02f, float minScale = 0.f) noexcept;

// Layout for a grid of cells (teletext, character displays, etc.)
struct GridLayout {
    float cw, ch;       // cell width, height
    float ox, oy;       // origin (top-left of grid)
    float gridW, gridH; // total grid size
    bool fits;          // whether grid fits in available area
};

// Compute layout for a grid of cells with given cell aspect ratio.
// - availW, availH: available display area
// - cols, rows: grid dimensions
// - cellAspect: cell aspect ratio (width/height, e.g. 7/9 for teletext)
// - margin: fraction of available space to leave as margin
// - minCellW: minimum cell width (0 = no minimum)
// Returns layout with cell size, origin, grid size, and fit status.
GridLayout computeGridLayout(float availW, float availH,
                             int cols, int rows, float cellAspect,
                             float margin = 0.02f, float minCellW = 0.f) noexcept;

// Convenience: compute layout for teletext (40x25, 7:9 cells)
GridLayout computeTeletextLayout(float availW, float availH) noexcept;

// Compute layout for a fixed-size content that should be centered and scaled to fit
// - contentW, contentH: content's natural size
// - availW, availH: available display area
// - margin: margin fraction
// - minScale: minimum scale
// Returns scale and centered position
ImageLayout computeFitLayout(float contentW, float contentH,
                             float availW, float availH,
                             float margin = 0.02f, float minScale = 0.f) noexcept;

} // namespace dect2
