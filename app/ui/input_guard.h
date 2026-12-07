// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #590 / #829: a modal popup that is open but drawn at a few pixels (an auto-sized window that measured 14x26) blocks every click
// behind it and cannot be seen, so the setup wizard and the tour "react to hover but ignore clicks". closeStrayModals() closes
// such a modal. Called once a frame before the windows are drawn; needs a live ImGui context (tests/app/test_input_guard.cpp).
#pragma once
#include "imgui.h"
#include "imgui_internal.h"

namespace ui {

// closes the lowest open modal popup whose window has stayed shown but smaller than minSide in either direction for minFrames
// consecutive frames (an auto-sized modal is tiny for its first frames while it measures itself, so one small frame proves nothing);
// returns how many it closed
inline int closeStrayModals(float minSide = 40.f, int minFrames = 30) {
    static ImVector<ImGuiID> ids;      // popups seen tiny last frame, with how many frames in a row
    static ImVector<int> frames;
    ImGuiContext& g = *ImGui::GetCurrentContext();
    ImVector<ImGuiID> nIds;
    ImVector<int> nFrames;
    int closeLevel = -1;
    for (int i = 0; i < g.OpenPopupStack.Size; i++) {
        const ImGuiWindow* w = g.OpenPopupStack[i].Window;
        if (!w || !(w->Flags & ImGuiWindowFlags_Modal) || !w->WasActive || w->Appearing) continue;
        if (w->HiddenFramesCannotSkipItems > 0 || w->HiddenFramesCanSkipItems > 0 || w->HiddenFramesForRenderOnly > 0) continue;   // still sizing itself
        if (w->Size.x >= minSide && w->Size.y >= minSide) continue;
        const ImGuiID id = g.OpenPopupStack[i].PopupId;
        int n = 1;
        for (int k = 0; k < ids.Size; k++) if (ids[k] == id) { n = frames[k] + 1; break; }
        nIds.push_back(id);
        nFrames.push_back(n);
        if (n >= minFrames && closeLevel < 0) closeLevel = i;
    }
    ids.swap(nIds);
    frames.swap(nFrames);
    if (closeLevel < 0) return 0;
    ids.clear();
    frames.clear();
    ImGui::ClosePopupToLevel(closeLevel, true);
    return 1;
}

}   // namespace ui
