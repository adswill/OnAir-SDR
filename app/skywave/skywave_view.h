// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Skywave view: the online HF sky simulator, shown in place of the receiver (docs/SKYWAVE-ENGINE.md).
#pragma once
struct App;
#include "dect2/skywave/skywave_client.h"
#include <cstdlib>

// whether this installation offers Skywave at all: the same answer for the tab and the Advanced menu
inline bool skyOffered() {
    static const bool v = !dect2::skywave::Client::enginePath().empty() || std::getenv("DECT2_SKYVIEW") != nullptr;
    return v;
}

bool& skyViewFlag();      // never saved; DECT2_SKYVIEW opens it (=demo fills it with sample data, =setup shows the first screen)
void skyPanel(App& a);    // the body of the view
void skyTick(App& a);     // every frame: microphone to the engine, and no transmission once the view is left
// why this station cannot transmit now, translated, the same words in both tabs; nullptr: it can
const char* skyWhyNot(const dect2::skywave::Snapshot& k);
