// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the options of the KAAL mark on the waterfall (core imprint.h), drawn inside the Transmit page's options area.
#include "kaalm_tx_settings.h"
#include "imgui.h"

namespace kaalapp {

void drawImprintOptions(KaalmTxSettings& k) {
    ImGui::Checkbox("KAAL mark on the waterfall", &k.imprint);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The signal draws the word KAAL on the waterfall of a receiver. It does not change the sound.");
    if (!k.imprint) return;
    ImGui::Indent();
    const char* const names[3] = {"Subtle", "Normal", "Bold"};
    ImGui::SetNextItemWidth(120);
    if (ImGui::BeginCombo("Strength", names[k.imprintStrength < 0 ? 0 : k.imprintStrength > 2 ? 2 : k.imprintStrength])) {
        for (int i = 0; i < 3; i++)
            if (ImGui::Selectable(names[i], k.imprintStrength == i)) k.imprintStrength = i;
        ImGui::EndCombo();
    }
    ImGui::Checkbox("Flip", &k.imprintFlip);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Tick this if the waterfall you watch adds new lines at the bottom instead of the top.");
    ImGui::Unindent();
}

}  // namespace kaalapp
