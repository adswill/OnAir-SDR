// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The placeholder Receive panel. The receive worker replaces this file (see rx_panel.h).
#include "rx_panel.h"
#include "imgui.h"

namespace kaalapp {

void drawRxPanel(AppState&) {
    ImGui::TextWrapped("Receive is not connected yet. It will take IQ from an rtl_tcp server and decode KAAL here.");
}

}  // namespace kaalapp
