// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "overview.h"
#include "stations_ui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace kaalapp::overview {

std::string clockText(double seconds) {
    const long s = seconds > 0 ? (long)std::floor(seconds + 0.5) : 0;
    char b[24];
    if (s >= 3600) std::snprintf(b, sizeof b, "%ld:%02ld:%02ld", s / 3600, (s / 60) % 60, s % 60);
    else std::snprintf(b, sizeof b, "%ld:%02ld", s / 60, s % 60);
    return b;
}

float Row::progress() const {
    if (!hasGuide || totalSec <= 0) return 0.f;
    return (float)std::max(0.0, std::min(1.0, elapsedSec / totalSec));
}

std::string Row::timeText() const {
    if (!hasGuide) return "";
    if (totalSec <= 0) return clockText(elapsedSec);
    return clockText(elapsedSec) + " / " + clockText(totalSec) + "  -" + clockText(std::max(0.0, totalSec - elapsedSec));
}

std::vector<Group> groupsFor(const AutoView& view, const std::vector<StationView>& stations) {
    std::vector<Group> g;
    const bool several = stations.size() > 1;
    for (const StationView& s : stations) {
        Group x;
        x.stationId = s.id; x.selected = s.selected; x.playingSlot = s.slot;
        if (several) x.where = stationsui::freqText(s.freqHz);
        x.tabs = s.channels;
        if (s.selected && view.kind != AutoKind::Searching) {   // the selected station's own view is the freshest (read at the same moment as the page)
            x.tabs = channelTabs(view);
            x.playingSlot = view.selected;
        }
        if (x.tabs.empty()) {   // not decoded yet: what the card knows
            AutoStationTab t;
            t.name = s.name; t.callsign = s.callsign; t.nowPlaying = s.text;
            x.tabs.push_back(std::move(t));
            x.playingSlot = 0;
        }
        g.push_back(std::move(x));
    }
    if (g.empty() && view.kind != AutoKind::Searching) {
        Group x;
        x.selected = true; x.tabs = channelTabs(view); x.playingSlot = view.selected;
        g.push_back(std::move(x));
    }
    return g;
}

std::vector<Row> buildRows(const std::vector<Group>& groups, size_t max) {
    std::vector<Row> rows;
    bool anySelected = false;
    for (const Group& g : groups) anySelected = anySelected || g.selected;
    for (const Group& g : groups) {
        for (size_t i = 0; i < g.tabs.size(); i++) {
            if (rows.size() >= max) return rows;
            const AutoStationTab& t = g.tabs[i];
            Row r;
            r.stationId = g.stationId; r.slot = (int)i; r.where = g.where;
            r.name = t.name.empty() ? "Station " + std::to_string(i + 1) : t.name;
            r.callsign = t.callsign == r.name ? "" : t.callsign;
            r.now = t.nowPlaying; r.bio = t.bio;
            r.live = t.live;
            r.other = anySelected && !g.selected;
            r.playing = g.selected && (int)i == g.playingSlot;
            if (t.guide.valid) {
                r.hasGuide = true;
                r.elapsedSec = t.guide.elapsedSec; r.totalSec = t.guide.durationSec;
                r.trackIndex = t.guide.trackIndex; r.trackCount = t.guide.trackCount;
                r.upcoming = t.guide.upcoming;
                if (!t.guide.upcoming.empty()) r.next = t.guide.upcoming.front().title;
            }
            rows.push_back(std::move(r));
        }
    }
    return rows;
}

}  // namespace kaalapp::overview
