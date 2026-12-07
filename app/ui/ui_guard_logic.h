// OnAir SDR - DVB-T2 / DVB-T / ATSC / ISDB-T / DMB / FM / DAB receiver
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// SPDX-License-Identifier: GPL-3.0-or-later
//
// The interface the startup guard opens with. After one unfinished start the guard tries the other interface (main_start.cpp); that
// switch is only a way through the broken start, not the user's choice, so it is undone by the first start of another version (an
// update that may have fixed the crash), unless the user switched interface by hand in between.
// #827: 5.1 crashed on start in the new interface's mode list, and its guard left everyone in the classic one for good (it kept no
// record of the switch). Once, a profile whose last crash report is that 5.1 crash and that is in the classic interface gets the new
// one back. Pure logic: tests/app/test_ui_guard.cpp.
#pragma once
#include <string>

namespace uiguard {

struct State {
    bool newUi = true;
    std::string flipVer;    // the version the guard switched interface in ("" = no switch pending)
    bool flipTo = false;    // the interface the guard switched to
    bool fix827Done = false;
};

enum class Note { None, Flipped, Restored };

// failedStarts: dect2::crash::failedStarts() (0 for a start with arguments). crashHead: the first line of the last crash report ("" =
// none). version: this build's version.
inline Note decide(State& s, int failedStarts, const std::string& version, const std::string& crashHead) {
    if (failedStarts >= 2) { s.flipVer.clear(); return Note::None; }   // the settings were set aside: the default interface
    if (failedStarts == 1) {
        s.newUi = !s.newUi;
        s.flipVer = version;
        s.flipTo = s.newUi;
        return Note::Flipped;
    }
    Note n = Note::None;
    if (!s.flipVer.empty() && s.flipVer != version) {
        if (s.newUi == s.flipTo) { s.newUi = !s.newUi; n = Note::Restored; }   // still the guard's interface: the user's one comes back
        s.flipVer.clear();
    }
    if (!s.fix827Done) {
        s.fix827Done = true;
        if (!s.newUi && crashHead.rfind("OnAir SDR 5.1 crashed", 0) == 0) { s.newUi = true; s.flipVer.clear(); n = Note::Restored; }
    }
    return n;
}

}  // namespace uiguard
