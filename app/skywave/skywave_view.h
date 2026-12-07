// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Skywave view: the online HF sky simulator, shown in place of the receiver (docs/SKYWAVE-ENGINE.md).
#pragma once
struct App;

bool& skyViewFlag();      // never saved; DECT2_SKYVIEW opens it (=demo fills it with sample data, =setup shows the first screen)
void skyPanel(App& a);    // the body of the view
void skyTick(App& a);     // every frame: microphone to the engine, and no transmission once the view is left
