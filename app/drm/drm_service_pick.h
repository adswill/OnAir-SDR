// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The audio service picked in the DRM list, given to the receiver of the station on show. With Whole span on every station has a receiver of its
// own, and a short id belongs to one station: each keeps its own pick. Tested by tests/app/test_drm_filter.cpp.
#pragma once
#include <map>

namespace drmpick {

struct ServicePick {
    int station = 0;             // the Whole span carrier the pick is for, 0: the single receiver
    int sentTo = -1, sent = -2;  // the last receiver told, and what
    std::map<int, int> kept;     // the picks of the other stations

    void stopped() { *this = ServicePick(); }
    // Every frame while running. carrier: the one on show (0: none yet, or Whole span off); pick: the chosen short id, -1 the first audio service;
    // tell(pick): false when that receiver is not there. True: another station is on show now (its own pick is back in `pick`).
    template <class F> bool step(int carrier, int& pick, F tell) {
        const bool moved = carrier > 0 && station > 0 && carrier != station;
        if (moved) {
            kept[station] = pick;
            const auto it = kept.find(carrier);
            pick = it == kept.end() ? -1 : it->second;
        }
        if (carrier > 0) station = carrier;
        if ((carrier != sentTo || pick != sent) && tell(pick)) { sentTo = carrier; sent = pick; }
        return moved;
    }
};

}  // namespace drmpick
