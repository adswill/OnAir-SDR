// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include "app_state.h"

namespace kaalapp {

// The whole window: the tabs Transmit, SimTX link, Receive and Settings. Saves the settings when they change.
void drawUi(AppState& s);
void loadSettings(AppState& s);

}  // namespace kaalapp
