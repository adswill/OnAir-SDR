// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Generic layout computation for scaling/centering content.
// Used by teletext, images, video, and any content that needs to fit in a display area.

#include "dect2/ui/layout.h"
#include <algorithm>

namespace dect2 {

ImageLayout computeImageLayout(float availW, float availH, float aspect,
                               float margin, float minScale) noexcept {
    // Apply margin
    float w = availW * (1.f - 2.f * margin);
    float h = availH * (1.f - 2.f * margin);
    float mx = availW * margin;
    float my = availH * margin;

    // Scale to fit preserving aspect
    float scaleX = w / aspect;
    float scaleY = h / 1.f;
    float scale = std::min(scaleX, scaleY);
    scale = std::max(scale, minScale);

    float wOut = aspect * scale;
    float hOut = scale;
    float x = mx + (w - wOut) * 0.5f;
    float y = my + (h - hOut) * 0.5f;

    return {scale, wOut, hOut, x, y, true};
}

GridLayout computeGridLayout(float availW, float availH,
                             int cols, int rows, float cellAspect,
                             float margin, float minCellW) noexcept {
    // Apply margin
    float w = availW * (1.f - 2.f * margin);
    float h = availH * (1.f - 2.f * margin);
    float mx = availW * margin;
    float my = availH * margin;

    // Cell aspect = width/height. Grid: cols * cellW x rows * cellH
    // Scale to fit: cellW = scale, cellH = scale / cellAspect
    float scaleX = w / cols;
    float scaleY = h / (rows / cellAspect);
    float scale = std::min(scaleX, scaleY) * 0.98f; // 98% to leave tiny margin
    scale = std::max(scale, minCellW);

    float cw = scale;
    float ch = scale / cellAspect;
    float gridW = cw * cols;
    float gridH = ch * rows;

    float ox = mx + (w - gridW) * 0.5f;
    float oy = my + (h - gridH) * 0.5f;

    return {cw, ch, ox, oy, gridW, gridH, gridW <= availW + 1e-3f && gridH <= availH + 1e-3f};
}

GridLayout computeTeletextLayout(float availW, float availH) noexcept {
    constexpr float kCellAspect = 7.f / 9.f;
    constexpr int kCols = 40, kRows = 25;
    return computeGridLayout(availW, availH, kCols, kRows, kCellAspect, 0.02f, 6.f / (7.f / 9.f));
}

ImageLayout computeFitLayout(float contentW, float contentH,
                             float availW, float availH,
                             float margin, float minScale) noexcept {
    return computeImageLayout(availW, availH, contentW / contentH, margin, minScale);
}

} // namespace dect2
