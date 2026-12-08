// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The incognito window (OnAir --incognito): the switch, the File menu entry and the badge.
#pragma once
#include "imgui.h"
#include "../i18n/i18n.h"
#include "dect2/common/incognito.h"

void incognitoArgs(int& argc, char** argv);   // takes --incognito out of the arguments and shuts the network gate; call first in main
void incognitoMenuItem();                     // File > New incognito window
void incognitoBadge();                        // once per frame, inside the ImGui frame

// Around a record or save button: greyed out in incognito, with the reason on hover. noSaveEnd() must follow the button.
inline void noSaveBegin() { ImGui::BeginDisabled(!dect2::incognito::maySave()); }
inline void noSaveEnd() {
    ImGui::EndDisabled();
    if (!dect2::incognito::maySave() && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr(dect2::incognito::kNoSave));
}
