// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the Receive panel hook. The receive worker (rtl_tcp, spectrum, waterfall, KAAL decode) replaces rx_panel_stub.cpp with its own
// implementation of drawRxPanel() and adds what it needs to AppState::rxNote / new members of AppState (app_state.h).
#pragma once
#include "app_state.h"

namespace kaalapp {

// Draws the contents of the Receive tab (inside ImGui::BeginTabItem). Called once per frame.
void drawRxPanel(AppState& s);

}  // namespace kaalapp
