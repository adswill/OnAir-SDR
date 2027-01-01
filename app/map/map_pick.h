// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The stations of the Whole span carriers on the Map. With Whole span on the single receiver gets no samples: what is heard is in the list of all
// carriers that the mode's own screen shows. Tested by tests/geo/test_maplayers.cpp.
#pragma once
#include "dect2/geo/maplayers.h"
#include <utility>
#include <vector>

namespace mappick {

// kept: the carriers' list for the map, which stays when another mode is chosen. list: the one on the screen; shown: it is this mode's; wide: Whole
// span decodes it. The single receiver at work again: its own list is the one to show.
template <class Tel> void keepWide(Tel& kept, bool wide, bool shown, bool running, const Tel& list) {
    if (!shown) return;
    if (wide || !running) kept = list; else kept = Tel();
}

// adds the markers that are not there yet
inline void addMissing(std::vector<dect2::MapMarker>& to, std::vector<dect2::MapMarker> more) {
    const size_t n = to.size();
    for (auto& m : more) {
        bool there = false;
        for (size_t i = 0; i < n && !there; i++) there = to[i].layer == m.layer && to[i].id == m.id;
        if (!there) to.push_back(std::move(m));
    }
}

}  // namespace mappick
