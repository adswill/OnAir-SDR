// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the fonts (Inter for text, JetBrains Mono for the frequency readout, the same embedded fonts as the main app) and a tidy style.
#pragma once
#include "imgui.h"

namespace kaalapp {
// Loads the fonts and applies the style; call once after CreateContext, before the first frame. Falls back to the built-in font if loading fails.
void setupStyle(ImGuiIO& io);
// The large monospace font of the frequency readout (null when the fonts did not load).
ImFont* bigFont();
}  // namespace kaalapp
