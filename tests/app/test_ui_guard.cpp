// OnAir SDR - DVB-T2 / DVB-T / ATSC / ISDB-T / DMB / FM / DAB receiver
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// SPDX-License-Identifier: GPL-3.0-or-later
// The startup guard's interface switch (app/ui/ui_guard_logic.h): undone after an update; #827's stuck profiles get the new interface back.
#include "ui/ui_guard_logic.h"
#include <cstdio>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
using namespace uiguard;
static const char* k51 = "OnAir SDR 5.1 crashed: exception 0x40000015, address OnAir.exe+0x1a2b3c [abort]";
int main() {
    {   // #827: 5.1 crashed, its guard saved the classic interface with no record: the new one comes back, once
        State s; s.newUi = false;
        CHECK(decide(s, 0, "5.1", k51) == Note::Restored); CHECK(s.newUi); CHECK(s.fix827Done);
        s.newUi = false;   // the user then picks classic by hand: kept
        CHECK(decide(s, 0, "5.1", k51) == Note::None); CHECK(!s.newUi);
    }
    {   // a classic user whose last crash was not the 5.1 one keeps classic
        State s; s.newUi = false;
        CHECK(decide(s, 0, "5.1", "OnAir SDR 5.0 crashed: signal 11 (SIGSEGV)") == Note::None); CHECK(!s.newUi);
        State t; t.newUi = false;
        CHECK(decide(t, 0, "5.2", "") == Note::None); CHECK(!t.newUi);
    }
    {   // the guard's switch: kept for this version, undone by the next one
        State s; s.newUi = true; s.fix827Done = true;
        CHECK(decide(s, 1, "5.2", "") == Note::Flipped); CHECK(!s.newUi); CHECK(s.flipVer == "5.2");
        CHECK(decide(s, 0, "5.2", "") == Note::None); CHECK(!s.newUi);              // same build: no loop back into the crash
        CHECK(decide(s, 0, "5.3", "") == Note::Restored); CHECK(s.newUi); CHECK(s.flipVer.empty());
        CHECK(decide(s, 0, "5.4", "") == Note::None); CHECK(s.newUi);
    }
    {   // switched back by hand before the update: nothing to undo
        State s; s.newUi = true; s.fix827Done = true;
        decide(s, 1, "5.2", "");
        s.newUi = true;
        CHECK(decide(s, 0, "5.3", "") == Note::None); CHECK(s.newUi); CHECK(s.flipVer.empty());
    }
    {   // the replaced 5.1 build still crashing in the new interface: one restore only, then the guard's classic stays (no crash loop)
        State s; s.newUi = false;
        decide(s, 0, "5.1", k51);
        CHECK(decide(s, 1, "5.1", "") == Note::Flipped); CHECK(!s.newUi);
        CHECK(decide(s, 0, "5.1", k51) == Note::None); CHECK(!s.newUi);
    }
    {   // two unfinished starts: defaults, no switch pending
        State s; s.flipVer = "5.1";
        CHECK(decide(s, 2, "5.2", "") == Note::None); CHECK(s.flipVer.empty());
    }
    std::printf(fails ? "%d failed\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
