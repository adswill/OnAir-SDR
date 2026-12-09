// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal multi-station UI logic: card order, text ellipsis, decode-box hit-testing, the card grid, and the multi-station settings round trip.
// Pure logic: no GUI.
#include "settings.h"
#include "stations_ui.h"
#include <cstdio>
#include <cstring>
#include <string>
#include "../common/test_util.h"

static kaalapp::StationView st(int id, double mhz, double bw = 10e3) {
    kaalapp::StationView s;
    s.id = id; s.freqHz = mhz * 1e6; s.bwHz = bw;
    return s;
}

int main() {
    using namespace stationsui;
    {   // cards go by frequency, stable on ties
        std::vector<kaalapp::StationView> v = {st(1, 144.82), st(2, 144.78), st(3, 144.80), st(4, 144.80)};
        const auto o = cardOrder(v);
        CHECK(o.size() == 4 && o[0] == 1 && o[1] == 2 && o[2] == 3 && o[3] == 0, "order %d %d %d %d", o[0], o[1], o[2], o[3]);
        CHECK(cardOrder({}).empty(), "empty order");
    }
    {   // ellipsis: 10 px per character
        auto m = [](const std::string& s) { return (float)s.size() * 10.f; };
        CHECK(ellipsize("short", 100.f, m) == "short", "fits");
        CHECK(ellipsize("exactly ten", 110.f, m) == "exactly ten", "exact fit");
        const std::string e = ellipsize("a long beacon text line", 100.f, m);
        CHECK(e == "a long...", "cut: '%s'", e.c_str());
        CHECK(m(e) <= 100.f, "width");
        CHECK(ellipsize("abcdefgh", 20.f, m) == "...", "only dots: '%s'", ellipsize("abcdefgh", 20.f, m).c_str());
        const std::string u = ellipsize("caf\xC3\xA9 \xC3\xA9\xC3\xA9\xC3\xA9\xC3\xA9", 70.f, m);   // never cuts inside a UTF-8 character
        bool ok = true;
        for (size_t i = 0; i + 3 < u.size(); i++) if (((unsigned char)u[i] & 0xC0) == 0xC0 && ((unsigned char)u[i + 1] & 0xC0) != 0x80) ok = false;
        CHECK(ok && u.size() >= 3 && u.compare(u.size() - 3, 3, "...") == 0, "utf8 cut");
    }
    {   // hit-testing: a click inside a station's box picks it; nearest centre wins in an overlap
        std::vector<kaalapp::StationView> v = {st(1, 144.800, 10e3), st(2, 144.8075, 10e3), st(3, 145.2, 20e3)};
        CHECK(hitStation(v, 144.800e6) == 1, "centre of 1");
        CHECK(hitStation(v, 144.8045e6) == 2, "overlap goes to nearest (2)");
        CHECK(hitStation(v, 144.8030e6) == 1, "overlap goes to nearest (1)");
        CHECK(hitStation(v, 145.2e6 + 11e3) == 3, "inside the wide box");
        CHECK(hitStation(v, 145.2e6 + 13e3) == -1, "outside");
        CHECK(hitStation(v, 100e6) == -1, "far away");
        CHECK(hitStation({}, 144.8e6) == -1, "no stations");
        CHECK(boxWidthHz(10e3) >= 10e3 && boxWidthHz(20e3) > boxWidthHz(10e3), "box width");
    }
    {   // the card grid
        CHECK(gridColumns(100.f, kCardW, kGap) == 1, "narrow still one column");
        CHECK(gridColumns(2 * kCardW + kGap, kCardW, kGap) == 2, "two fit exactly");
        CHECK(gridColumns(2 * kCardW + kGap - 1, kCardW, kGap) == 1, "one pixel short");
        CHECK(gridRows(0, 3) == 0 && gridRows(3, 3) == 1 && gridRows(4, 3) == 2, "rows");
        CHECK(stripHeight(0, 1000.f, 500.f) == stripHeight(1, 1000.f, 500.f), "an empty strip keeps one row");
        CHECK(stripHeight(8, 300.f, 200.f) == 200.f, "capped");
        CHECK(freqText(144.8e6) == "144.800 MHz", "freq text");
    }
    {   // settings: defaults, clamping, round trip
        kaalapp::Settings s;
        CHECK(s.multi.multi && s.multi.multiAuto && s.multi.multiMax == 8 && !s.multi.multiMonitorAll && s.multi.lastCallsign.empty(), "defaults");
        s.multi.multiAuto = false; s.multi.multiMax = 3; s.multi.multiRateMsps = 2.048; s.multi.multiMonitorAll = true; s.multi.lastCallsign = "ly2abc";
        const kaalapp::Settings t = kaalapp::Settings::parse(s.text());
        CHECK(!t.multi.multiAuto && t.multi.multiMax == 3 && t.multi.multiRateMsps == 2.048 && t.multi.multiMonitorAll && t.multi.lastCallsign == "ly2abc", "round trip");
        CHECK(!t.multi.useMulti(), "auto off means the single decoder");
        kaalapp::Settings b;
        b.multi.multiMax = 99; b.multi.multiRateMsps = 50; b.multi.lastCallsign = std::string(80, 'x');
        b.sanitize();
        CHECK(b.multi.multiMax == 8 && b.multi.multiRateMsps == 2.4 && b.multi.lastCallsign.size() == 32, "clamped");
        const kaalapp::Settings old = kaalapp::Settings::parse("callsign=ly2abc\n");   // a file from before the multi receiver: defaults
        CHECK(old.multi.useMulti() && old.multi.multiMax == 8, "old file");
    }
    return testSummary("kaalapp_multi_ui");
}
