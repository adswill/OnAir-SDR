// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Development only (macOS, built with -DONAIR_HOT_RELOAD=ON): changed interface code goes into the running program. tools/ui_live.sh compiles
// the one file that was saved into a small library in the folder ONAIR_HOT_DIR; tick(), between two frames, loads it and points every call of
// the old functions at the new ones. Variables with a name visible to other files keep their value; `static` ones of that file start anew.
#pragma once
namespace hotreload {
void tick();   // main thread, no frame open; nothing in a normal build
}  // namespace hotreload
