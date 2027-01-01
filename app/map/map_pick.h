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

// What one receiver's carriers have heard, taken every frame whether the Map is drawn or not (once a second is enough for a map).
// family: the mode chosen, which is ahead of the list for a moment after a change; that list says nothing about either mode.
struct Heard {
    dect2::PacketTelemetry packet;
    dect2::DmrTelemetry dmr;
    double at = -1e9;
    void tick(double now, bool wide, int standard, int family, bool running, const dect2::PacketTelemetry& p, const dect2::DmrTelemetry& d) {
        if (standard != family + 1 || (standard != 25 && standard != 10) || now - at < 1.0) return;
        at = now;
        keepWide(packet, wide, standard == 25, running, p);
        keepWide(dmr, wide, standard == 10, running, d);
    }
};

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
