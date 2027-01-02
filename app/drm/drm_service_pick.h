// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The audio service picked in the DRM list, given to the receiver of the station on show. With Whole span on every station has a receiver of its
// own, and a short id belongs to one station: each keeps its own pick. A station is known by its frequency, as a carrier found again after a
// fade has a new id. Tested by tests/app/test_drm_filter.cpp.
#pragma once
#include <cmath>
#include <utility>
#include <vector>

namespace drmpick {

constexpr double kSameHz = 2500;   // DRM channels are 4.5 kHz apart or more

struct ServicePick {
    double station = 0;          // Hz of the Whole span station the pick is for, 0: the single receiver
    int id = 0;                  // its carrier id
    int sentTo = -1, sent = -2;  // the last receiver told, and what
    std::vector<std::pair<double, int>> kept;   // the picks of the other stations, by Hz

    void stopped() { *this = ServicePick(); }
    // Every frame while running. carrier: the one on show (0: none yet, or Whole span off), hz: its frequency; pick: the chosen short id, -1 the
    // first audio service; tell(pick): false when that receiver is not there. True: another station is on show now (its own pick is back in `pick`).
    template <class F> bool step(int carrier, double hz, int& pick, F tell) {
        // the same id is the same station: after a retune its frequency is off by the step for a moment
        const bool moved = carrier > 0 && carrier != id && station > 0 && std::fabs(hz - station) > kSameHz;
        if (moved) {
            slot(station) = pick;
            pick = slot(hz);
        }
        if (carrier > 0) { if (moved || station <= 0 || carrier == id) station = hz; id = carrier; }
        if ((carrier != sentTo || pick != sent) && tell(pick)) { sentTo = carrier; sent = pick; }
        return moved;
    }

private:
    int& slot(double hz) {
        for (auto& k : kept) if (std::fabs(k.first - hz) <= kSameHz) return k.second;
        kept.push_back({hz, -1});
        return kept.back().second;
    }
};

// what one receiver (RX 1 .. RX 4) has picked; each App has one, as every receiver is ticked in every frame
struct Receiver {
    float pushedVol = -1; bool pushedMute = false; int chanPushed = -1;   // the sound and the channel filter this receiver was last given (each receiver its own)
    int sel = -1;       // short id of the audio service, -1: the first
    int dataSel = -1;   // short id of the data service shown instead of the audio one, -1 none
    bool running = false;
    ServicePick pick;
    template <class F> void frame(bool run, int carrier, double hz, F tell) {
        if (!running) pick.stopped();
        if (run && pick.step(carrier, hz, sel, tell)) dataSel = -1;   // the other station's data service
        running = run;
    }
};

}  // namespace drmpick
