// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The live list of the scan tab (app/scan/tv_scan_rows.h): which channels it shows, their states and the progress text.
#include "../../app/scan/tv_scan_rows.h"
#include <cstdio>
using namespace dect2;

static int fails = 0;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL: %s\n", what); fails++; } } while (0)

static ScanRow row(double mhz, ScanState st, bool seen = false, std::vector<std::string> sv = {}) {
    ScanRow w; w.state = st; w.result.freqMHz = mhz; w.result.seen = w.result.t2 = seen; w.result.services = std::move(sv);
    return w;
}
static std::string text(const char* phase, const std::vector<ScanRow>& rows, bool names = true) {
    ScanProgress p; p.running = true; p.phase = phase;
    const tvscan::Say s = tvscan::progressText(p, rows, names);
    char b[200];
    if (s.counted) snprintf(b, sizeof b, s.text, s.done, s.total); else snprintf(b, sizeof b, "%s", s.text);
    return b;
}

int main() {
    const std::vector<ScanRow> live = {row(474, ScanState::Unseen), row(482, ScanState::Signal), row(490, ScanState::Named), row(498, ScanState::Decoding, true),
        row(506, ScanState::NamesPending, true), row(514, ScanState::Doubtful), row(522, ScanState::Final), row(530, ScanState::Final, true, {"News"})};
    auto r = tvscan::rows(true, live, {});
    CHECK(r.size() == 5 && r[0].result.freqMHz == 490 && r[4].result.freqMHz == 530, "found channels are listed, empty and foreign ones are not");
    CHECK(std::string(tvscan::stateText(r[0], true, false)) == "found" && std::string(tvscan::stateText(r[1], true, false)) == "reading names" &&
          std::string(tvscan::stateText(r[4], true, false)) == "done", "the state of each");
    CHECK(text("looking at every channel", r) == "Looking at the band", "the first look");
    CHECK(text("reading services", r) == "Reading channel names, 1 of 5" && text("looking for DVB-T2 / DVB-T", r, false) == "Reading channels, 1 of 5", "the counts are those of the list");
    CHECK(text("tuning", {row(530, ScanState::Final, true)}) == "Checking weak signals", "nothing listed is left to read");
    CHECK(text("opening the radio again", r) == "opening the radio again", "a message of the scanner stays as it is");

    // the guide visit begins with an empty result: the names stay
    const ScanResult known = row(498, ScanState::Final, true, {"One", "Two"}).result;
    r = tvscan::rows(true, {row(498, ScanState::Decoding, true)}, {known});
    CHECK(r.size() == 1 && r[0].state == ScanState::Decoding && r[0].result.services.size() == 2, "names read before stay on the screen");
    // finished, stopped or restored: the results alone, so no channel stays "found" for ever
    r = tvscan::rows(false, live, {known, row(522, ScanState::Final).result});
    CHECK(r.size() == 1 && r[0].state == ScanState::Final && r[0].result.freqMHz == 498, "after the scan the results are listed");
    printf(fails ? "tv scan rows: FAILED\n" : "tv scan rows: ok\n");
    return fails ? 1 : 0;
}
