// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: drawing of the channel overview (rows come from overview.h). English only.
#pragma once
#include "overview.h"

namespace kaalapp::overview {

struct Pick { bool clicked = false; int stationId = -1; int slot = 0; };

// Height of one row for a list availW wide (two lines when wide, four when narrow).
float rowHeight(float availW);
// The height the list should have for n rows: all of them when they fit under maxH, else maxH (the list scrolls).
float overviewHeight(size_t rows, float availW, float maxH);
// The list in its own scrolling box, height tall. The playing channel is highlighted; the click is returned.
Pick drawOverview(const std::vector<Row>& rows, float height);

}  // namespace kaalapp::overview
