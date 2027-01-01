// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the rewind (timemachine_ui.cpp) remembers of one receiver from frame to frame: the end of a save and the squelch opening. Every
// receiver has its own (App::rewind). Tests: tests/source/test_time_machine.cpp.
#pragma once

struct RewindEdge {
    bool wasSaving = false, squelchWas = false;
    double lastTrigger = -100;   // when the last save was started, in seconds
    // true once, when a save has ended
    bool saveEnded(bool saving) { const bool e = wasSaving && !saving; wasSaving = saving; return e; }
    // true when the squelch has just opened and a save may start: not while one runs, nor within post + 5 s of the last
    bool squelchOpened(bool open, bool armed, bool saving, double now, int post) {
        const bool t = armed && open && !squelchWas && !saving && now - lastTrigger > post + 5;
        squelchWas = open;
        return t;
    }
};
