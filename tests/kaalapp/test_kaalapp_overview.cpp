// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The channel overview of the onair-kaal Receive page. Part 1: a synthetic two-station broadcast (each slot with its own metadata and its own song
// guide) is received while slot A plays; the view must carry the name, the song playing, the progress and the next song of BOTH slots, not only of
// the playing one. Part 2: the pure row logic (one row per channel, the playing one marked, time text, next song, the cap, the single-station card).
#include "auto_rx.h"
#include "kaalm_rx.h"
#include "overview.h"
#include "dect2/kaalm/generator.h"
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
namespace ov = kaalapp::overview;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static std::vector<float> tone(double hz, double sec) {
    std::vector<float> x((size_t)(sec * 48000) * 2);
    for (size_t i = 0; i < x.size() / 2; i++) { const float v = (float)(0.3 * std::sin(2 * M_PI * hz * (double)i / 48000.0)); x[2 * i] = v; x[2 * i + 1] = v * 0.9f; }
    return x;
}

static GuideSchedule schedule(const std::vector<std::pair<const char*, int>>& t, int doneSec) {
    GuideSchedule s;
    s.trackCount = (uint16_t)t.size();
    double start = -(double)doneSec;
    for (size_t i = 0; i < t.size(); i++) {
        GuideTrack k; k.counter = (uint16_t)(i + 1); k.title = t[i].first; k.durationSec = (uint16_t)t[i].second; k.startSec = start;
        s.tracks.push_back(k);
        start += t[i].second;
    }
    return s;
}

static kaalapp::AutoStationTab tab(const char* name, const char* cs, const char* now, bool guide, double el, int total, const char* next) {
    kaalapp::AutoStationTab t;
    t.name = name; t.callsign = cs; t.nowPlaying = now; t.live = true;
    if (guide) {
        t.guide.valid = true; t.guide.elapsedSec = el; t.guide.durationSec = total; t.guide.trackIndex = 1; t.guide.trackCount = 3;
        if (next) { GuideEntry e; e.counter = 2; e.title = next; e.durationSec = 100; t.guide.upcoming.push_back(e); }
    }
    return t;
}

int main() {
    // ---- 1. the receiver exposes every slot, whichever one plays ----
    {
        const double sec = 22 * 2.4;
        Generator g;
        g.setProfile(ProfileId::Layered2x24);
        SlotInput a; a.pcm = tone(440, sec); a.name = "Alpha FM"; a.callsign = "ALPHA";
        SlotInput b; b.pcm = tone(660, sec); b.name = "Beta Radio"; b.callsign = "BETA";
        g.setSlot(0, a); g.setSlot(1, b);
        StationMetadata ma; ma.stationName = "Alpha FM"; ma.callsign = "ALPHA"; ma.nowPlaying = "Song A1"; ma.bio = "About alpha";
        StationMetadata mb; mb.stationName = "Beta Radio"; mb.callsign = "BETA"; mb.nowPlaying = "Song B1"; mb.bio = "About beta";
        g.setSlotMetadata(0, ma); g.setSlotMetadata(1, mb);
        g.setSlotGuide(0, schedule({{"Song A1", 240}, {"Song A2", 200}, {"Song A3", 180}}, 60));
        g.setSlotGuide(1, schedule({{"Song B1", 300}, {"Song B2", 150}}, 10));
        const std::vector<cf32> iq = g.renderBaseband();
        kaalapp::KaalmRx rx(ProfileId::Layered2x24);
        rx.setSilent(true);
        rx.configure(48000);
        rx.setPlaySlot(0);   // slot B is never selected
        for (size_t o = 0; o < iq.size(); o += 16384) rx.feed(iq.data() + o, std::min<size_t>(16384, iq.size() - o));
        const kaalapp::KaalmRxView v = rx.view();
        CHECK(v.locked && v.slotInfo.size() == 2 && v.selected == 0, "locked %d, slots %zu, selected %d", (int)v.locked, v.slotInfo.size(), v.selected);
        if (v.slotInfo.size() == 2) {
            const kaalapp::KaalmSlotView& A = v.slotInfo[0];
            const kaalapp::KaalmSlotView& B = v.slotInfo[1];
            CHECK(A.stationName == "Alpha FM" && A.nowPlaying == "Song A1", "slot A '%s' / '%s'", A.stationName.c_str(), A.nowPlaying.c_str());
            CHECK(B.stationName == "Beta Radio" && B.callsign == "BETA" && B.nowPlaying == "Song B1" && B.bio == "About beta", "slot B (not playing) '%s' '%s' '%s' '%s'",
                  B.stationName.c_str(), B.callsign.c_str(), B.nowPlaying.c_str(), B.bio.c_str());
            CHECK(A.guide.valid && A.guide.durationSec == 240 && A.guide.elapsedSec >= 60, "slot A guide: valid %d, %d s, elapsed %.0f", (int)A.guide.valid, A.guide.durationSec, A.guide.elapsedSec);
            CHECK(B.guide.valid && B.guide.durationSec == 300 && B.guide.elapsedSec >= 10, "slot B guide: valid %d, %d s, elapsed %.0f", (int)B.guide.valid, B.guide.durationSec, B.guide.elapsedSec);
            CHECK(!A.guide.upcoming.empty() && A.guide.upcoming[0].title == "Song A2", "slot A next '%s'", A.guide.upcoming.empty() ? "" : A.guide.upcoming[0].title.c_str());
            CHECK(!B.guide.upcoming.empty() && B.guide.upcoming[0].title == "Song B2", "slot B next '%s'", B.guide.upcoming.empty() ? "" : B.guide.upcoming[0].title.c_str());
            // as the page gets it: one row per slot, with the time and the next song
            kaalapp::AutoView av;
            av.kind = kaalapp::AutoKind::Music; av.selected = v.selected;
            for (const auto& s : v.slotInfo) {
                kaalapp::AutoStationTab t;
                t.name = s.stationName; t.live = s.controlOk; t.callsign = s.callsign; t.nowPlaying = s.nowPlaying; t.guide = s.guide;
                av.stations.push_back(t);
            }
            const std::vector<ov::Row> rows = ov::buildRows(ov::groupsFor(av, {}));
            CHECK(rows.size() == 2 && rows[0].playing && !rows[1].playing, "rows %zu", rows.size());
            if (rows.size() == 2) {
                CHECK(rows[1].now == "Song B1" && rows[1].next == "Song B2" && rows[1].totalSec == 300 && rows[1].progress() > 0.f, "row B '%s' next '%s' %d s progress %.3f", rows[1].now.c_str(), rows[1].next.c_str(), rows[1].totalSec, (double)rows[1].progress());
            }
        }
    }

    // ---- 2. the row logic ----
    {
        kaalapp::AutoView v;
        v.kind = kaalapp::AutoKind::Music; v.selected = 1;
        v.stations = {tab("Alpha", "AAA", "Song A", true, 65, 187, "Next A"), tab("Beta", "BBB", "Song B", false, 0, 0, nullptr)};
        const std::vector<ov::Row> r = ov::buildRows(ov::groupsFor(v, {}));
        CHECK(r.size() == 2 && !r[0].playing && r[1].playing, "playing row follows the selected slot");
        CHECK(r.size() == 2 && r[0].timeText() == "1:05 / 3:07  -2:02", "time text '%s'", r.empty() ? "" : r[0].timeText().c_str());
        CHECK(r.size() == 2 && r[0].next == "Next A" && r[0].hasGuide && std::fabs(r[0].progress() - 65.f / 187.f) < 1e-4, "next / progress");
        CHECK(r.size() == 2 && !r[1].hasGuide && r[1].next.empty() && r[1].timeText().empty() && r[1].progress() == 0.f, "no guide: no progress, no next");

        // one station: one card
        kaalapp::AutoView one;
        one.kind = kaalapp::AutoKind::Music; one.stationName = "Solo"; one.callsign = "SOLO"; one.nowPlaying = "Tune";
        const std::vector<ov::Row> r1 = ov::buildRows(ov::groupsFor(one, {}));
        CHECK(r1.size() == 1 && r1[0].name == "Solo" && r1[0].now == "Tune" && r1[0].playing, "single card");
        kaalapp::AutoView none;
        CHECK(ov::buildRows(ov::groupsFor(none, {})).empty(), "searching: no rows");

        // two tuned stations: the other one's channels come with its frequency; the cap is 8
        std::vector<kaalapp::StationView> sv(2);
        sv[0].id = 1; sv[0].freqHz = 144.8e6; sv[0].selected = true; sv[0].slot = 1;
        sv[1].id = 2; sv[1].freqHz = 145.2e6; sv[1].channels = {tab("Harbour", "HRBR", "News", true, 10, 100, "Weather")};
        const std::vector<ov::Row> r2 = ov::buildRows(ov::groupsFor(v, sv));
        CHECK(r2.size() == 3, "rows %zu", r2.size());
        if (r2.size() == 3) {
            CHECK(r2[0].stationId == 1 && r2[2].stationId == 2 && r2[2].where == "145.200 MHz" && r2[2].next == "Weather" && !r2[2].playing, "other station row");
            CHECK(r2[1].playing && r2[1].slot == 1, "playing row");
        }
        std::vector<ov::Group> many(1);
        for (int i = 0; i < 12; i++) many[0].tabs.push_back(tab("X", "", "n", false, 0, 0, nullptr));
        CHECK(ov::buildRows(many).size() == ov::kMaxRows, "capped at %zu", ov::kMaxRows);
        {   // the services list: every card carries the whole guide, other stations are marked, up to 16 rows
            CHECK(r2.size() == 3 && !r2[0].other && !r2[1].other && r2[2].other, "other-station flag");
            CHECK(!r2.empty() && !r2[0].upcoming.empty() && r2[0].upcoming.size() >= 1, "row keeps the up-next list");
            std::vector<ov::Group> sixteen(1);
            sixteen[0].selected = true;
            for (int i = 0; i < 20; i++) sixteen[0].tabs.push_back(tab("X", "", "n", false, 0, 0, nullptr));
            CHECK(ov::buildRows(sixteen, ov::kMaxServices).size() == 16, "services list holds 16");
        }
        CHECK(ov::clockText(3723) == "1:02:03" && ov::clockText(-4) == "0:00", "clock text");
    }
    if (g_fail) { printf("kaalapp_overview: %d FAILED\n", g_fail); return 1; }
    printf("kaalapp_overview: OK\n");
    return 0;
}
