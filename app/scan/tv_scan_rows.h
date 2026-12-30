// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the scan tab of the TV modes shows of a running or finished channel scan: the listed channels, the state of each and the progress
// in plain words. Pure, tested in tests/app/test_tv_scan_rows.cpp; the texts go through tr() where they are shown.
#pragma once
#include "dect2/engine/scanner.h"
#include <cmath>
#include <string>
#include <vector>

#ifndef N_
#define N_(s) s
#endif

namespace tvscan {

// Listed: a channel where the scanned standard was found or named. Not the empty ones, nor signals of another kind.
inline bool listed(const dect2::ScanRow& w) {
    using S = dect2::ScanState;
    if (w.state == S::Final) return w.result.seen;
    return w.result.seen || w.state == S::Named || w.state == S::Decoding || w.state == S::NamesPending || w.state == S::Doubtful;
}

// The rows of the list. While a scan runs they are the live ones; afterwards, and for a list restored from the last run, the results.
inline std::vector<dect2::ScanRow> rows(bool running, const std::vector<dect2::ScanRow>& live, const std::vector<dect2::ScanResult>& results) {
    std::vector<dect2::ScanRow> out;
    if (!running) {
        for (const auto& r : results) if (r.seen) out.push_back({dect2::ScanState::Final, r});
        return out;
    }
    for (const auto& w : live) {
        if (!listed(w)) continue;
        out.push_back(w);
        // a second visit (the programme guides) starts with an empty result: what the first one read stays on the screen
        if (w.state != dect2::ScanState::Final && w.result.services.empty())
            for (const auto& r : results) if (std::fabs(r.freqMHz - w.result.freqMHz) < 1e-6 && r.seen) out.back().result = r;
    }
    return out;
}

inline bool readingGuides(const dect2::ScanProgress& p) { return p.phase == "reading the programme guides"; }

inline const char* stateText(const dect2::ScanRow& w, bool names, bool guides) {
    switch (w.state) {
        case dect2::ScanState::Decoding: return guides ? N_("reading the guide") : names ? N_("reading names") : N_("reading the signal");
        case dect2::ScanState::NamesPending: return N_("names follow");
        case dect2::ScanState::Doubtful: return N_("weak, trying again");
        case dect2::ScanState::Final: return N_("done");
        default: return N_("found");
    }
}

// The progress line. counted: the text takes two numbers, the finished channels and the listed ones.
struct Say { const char* text; bool counted = false; int done = 0, total = 0; };
inline Say progressText(const dect2::ScanProgress& p, const std::vector<dect2::ScanRow>& shown, bool names) {
    const std::string& s = p.phase;
    if (s == "starting") return {N_("Opening the radio")};
    if (s == "looking at every channel") return {N_("Looking at the band")};
    if (s == "looking again at the quiet channels") return {N_("Looking again at the quiet channels")};
    if (s == "optimising the gain") return {N_("Optimising the gain")};
    if (readingGuides(p)) return {N_("Reading the programme guides")};
    if (s == "tuning" || s == "reading services" || s.rfind("looking for ", 0) == 0) {
        Say r{names ? N_("Reading channel names, %d of %d") : N_("Reading channels, %d of %d"), true};
        for (const auto& w : shown) { r.total++; if (w.state == dect2::ScanState::Final) r.done++; }
        if (r.done < r.total) return r;
        return {N_("Checking weak signals")};   // every listed channel is done: what is left showed power, but no name
    }
    return {p.phase.c_str()};   // a message of the scanner (the radio is opened again, ...); valid as long as p
}

} // namespace tvscan
