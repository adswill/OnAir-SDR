// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #590 / #829: a modal popup that is open but drawn at a few pixels (an auto-sized window that measured 14x26) blocks every click
// behind it and cannot be seen, so the setup wizard and the tour "react to hover but ignore clicks". closeStrayModals() closes
// such a modal. Called once a frame before the windows are drawn; needs a live ImGui context (tests/app/test_input_guard.cpp).
#pragma once
#include "imgui.h"
#include "imgui_internal.h"

namespace ui {

// closes the lowest open modal popup whose window is shown but smaller than minSide in either direction; returns how many it closed
inline int closeStrayModals(float minSide = 40.f) {
    ImGuiContext& g = *ImGui::GetCurrentContext();
    for (int i = 0; i < g.OpenPopupStack.Size; i++) {
        const ImGuiWindow* w = g.OpenPopupStack[i].Window;
        if (!w || !(w->Flags & ImGuiWindowFlags_Modal) || !w->WasActive || w->Appearing) continue;
        if (w->HiddenFramesCannotSkipItems > 0 || w->HiddenFramesCanSkipItems > 0 || w->HiddenFramesForRenderOnly > 0) continue;   // still sizing itself
        if (w->Size.x >= minSide && w->Size.y >= minSide) continue;
        ImGui::ClosePopupToLevel(i, true);
        return 1;
    }
    return 0;
}

}   // namespace ui
