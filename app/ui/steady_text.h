// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include <cmath>
#include <cstdio>
#include "imgui.h"

// The show / hide control of a message place (noteFold() in widgets.cpp is the one the program keeps with its settings).
struct SteadyFold {
    bool open = true;
    const char* show = "Show messages";   // the name and tooltip of the control
    const char* hide = "Hide messages";
    void (*save)(bool open) = nullptr;
};

inline float steadyTextHeight(int lines, bool open) { return std::ceil((float)(open ? lines : 1) * ImGui::GetTextLineHeight()); }

// A message that comes and goes above controls: its place always has the same height, so nothing below it moves when it appears, changes or
// ends ("" = no message, the place stays). Text longer than the place scrolls inside it, the tooltip shows all of it. With a fold the place can
// be folded to one thin line, where "(!)" tells that there is a message. Returns whether the pointer is over the text.
inline bool steadyText(const char* id, int lines, const ImVec4& colour, const char* text, SteadyFold* fold = nullptr) {
    const bool open = !fold || fold->open;
    bool hovered = false;
    if (fold) {
        const float h = steadyTextHeight(1, false);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        char label[128];
        snprintf(label, sizeof label, "%.100s###fold", open ? fold->hide : fold->show);
        ImGui::PushID(id);
        const bool hit = ImGui::InvisibleButton(label, ImVec2(h, h));
        ImGui::PopID();
        const bool over = ImGui::IsItemHovered();
        const float r = h * 0.22f;
        const ImVec2 c(p.x + h * 0.5f, p.y + h * 0.5f);
        const ImU32 col = ImGui::GetColorU32(over ? ImGuiCol_Text : ImGuiCol_TextDisabled);
        if (open) ImGui::GetWindowDrawList()->AddTriangleFilled(ImVec2(c.x - r, c.y - r * 0.6f), ImVec2(c.x + r, c.y - r * 0.6f), ImVec2(c.x, c.y + r * 0.8f), col);
        else ImGui::GetWindowDrawList()->AddTriangleFilled(ImVec2(c.x - r * 0.6f, c.y - r), ImVec2(c.x - r * 0.6f, c.y + r), ImVec2(c.x + r * 0.8f, c.y), col);
        if (over) ImGui::SetTooltip("%s", open ? fold->hide : fold->show);
        if (hit) { fold->open = !open; if (fold->save) fold->save(fold->open); }   // drawn from the next frame on
        if (open || text[0]) ImGui::SameLine(0, h * 0.25f);
    }
    if (!open) {
        if (text[0]) { ImGui::TextColored(colour, "(!)"); hovered = ImGui::IsItemHovered(); }
    } else {
        if (ImGui::BeginChild(id, ImVec2(0, steadyTextHeight(lines, true)), ImGuiChildFlags_None, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBackground) && text[0]) {
            ImGui::PushTextWrapPos(0);
            ImGui::TextColored(colour, "%s", text);
            ImGui::PopTextWrapPos();
            hovered = ImGui::IsItemHovered();
        }
        ImGui::EndChild();
    }
    if (hovered && ImGui::BeginTooltip()) {
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30);
        ImGui::TextUnformatted(text);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
    return hovered;
}
