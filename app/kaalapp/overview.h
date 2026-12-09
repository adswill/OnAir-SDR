// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the "On this signal" overview of the Receive page. One row per channel the receiver can hear at once (every slot of the locked
// signal, and the warm stations of the other tuned frequencies): name, callsign, what is playing, how far it has got, the next song. overview.cpp
// holds the pure parts (rows from the receiver's views), overview_ui.cpp draws them. English only.
#pragma once
#include "auto_rx.h"
#include "station_view.h"
#include <string>
#include <vector>

namespace kaalapp::overview {

constexpr size_t kMaxRows = 8;
constexpr size_t kMaxServices = 16;   // the services list of the Receive page

struct Row {
    int stationId = -1;          // the multi-station receiver's id (-1 with the single receiver)
    int slot = 0;                // the channel inside that station's signal
    std::string name, callsign;
    std::string where;           // "145.200 MHz" when several stations are tuned, else empty
    std::string now, next, bio;  // what is playing, the next song, the short description (each may be empty)
    bool live = false;           // decoded: it can be played at once
    bool playing = false;        // this is the channel you hear
    bool hasGuide = false;       // the station sends a song guide: progress and next are known
    double elapsedSec = 0;
    int totalSec = 0;            // 0 = length unknown
    int trackIndex = 0, trackCount = 0;
    std::vector<dect2::kaalm::GuideEntry> upcoming;   // the guide's next songs (shown whole on the services list)
    bool other = false;          // a station of another frequency while one station is selected (listed under "Other stations found")
    float progress() const;      // 0 .. 1
    std::string timeText() const;   // "1:05 / 3:07  -2:02", or just "1:05" while the length is unknown
};

// "3:07", "1:02:03" for an hour or more; negative counts as 0 (the same text the guide shows).
std::string clockText(double seconds);

// The channels of one signal.
struct Group {
    int stationId = -1;
    std::string where;
    int playingSlot = 0;
    bool selected = false;       // the station you listen to
    std::vector<AutoStationTab> tabs;
};
// Groups from what the Receive page has: the multi-station list when there is one (each warm station brings all its channels), else the single
// receiver's view. view is the selected station's view (it carries the live guide of its channels).
std::vector<Group> groupsFor(const AutoView& view, const std::vector<StationView>& stations);

// One row per channel: groups in the given order, channels in slot order, at most max rows.
std::vector<Row> buildRows(const std::vector<Group>& groups, size_t max = kMaxRows);

}  // namespace kaalapp::overview
