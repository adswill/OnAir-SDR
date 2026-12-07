// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Name cell of the airband channel table: click to rename, right-click to remove the channel. Only ImGui, so a test can click it.
#pragma once
#include "imgui.h"
#include <cstdio>
#include <string>

namespace airui {

enum class NameAct { None, Remove, Renamed };

// editing is the row being renamed (-1: none), buf holds the text while it is typed
inline NameAct nameCell(std::string& label, int row, int& editing, bool& editFocus, char* buf, size_t cap, float width) {
    NameAct act = NameAct::None;
    if (editing == row) {
        // the field takes the keys at once; Enter or a click elsewhere keeps the name, Escape drops it, right-click removes the
        // channel. Before, the field stayed open after a click elsewhere and the row could then not be removed or edited (#148).
        ImGui::SetNextItemWidth(width);
        if (editFocus) ImGui::SetKeyboardFocusHere();
        ImGui::InputText("##ed", buf, cap, ImGuiInputTextFlags_AutoSelectAll);   // reopening the same field kept the old cursor, so typing appended
        if (ImGui::IsItemActive()) editFocus = false;
        if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) act = NameAct::Remove;
        else if (ImGui::IsItemDeactivated()) {
            if (!ImGui::IsKeyPressed(ImGuiKey_Escape)) { label = buf; act = NameAct::Renamed; }
            editing = -1;
        } else if (!ImGui::IsItemActive() && !ImGui::IsItemHovered() && ImGui::IsMouseClicked(0)) editing = -1;
    } else {
        // a Selectable, not plain text (#844): text lets the press start moving the window, which refuses the keyboard focus the field asks
        // for; and an unnamed channel was only a "-" a few pixels wide
        const std::string shown = (label.empty() ? std::string("-") : label) + "##name";
        const float textW = ImGui::CalcTextSize(shown.c_str(), nullptr, true).x;
        if (ImGui::Selectable(shown.c_str(), false, 0, ImVec2(textW > width ? textW : width, 0))) { editing = row; editFocus = true; snprintf(buf, cap, "%s", label.c_str()); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Click to rename; right-click to remove the channel.");
        if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) act = NameAct::Remove;
    }
    return act;
}

}  // namespace airui
