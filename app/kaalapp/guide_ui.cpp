// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "guide_ui.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace kaalapp {

std::string guideClock(double seconds) {
    const long s = seconds > 0 ? (long)std::floor(seconds + 0.5) : 0;
    char b[24];
    if (s >= 3600) std::snprintf(b, sizeof b, "%ld:%02ld:%02ld", s / 3600, (s / 60) % 60, s % 60);
    else std::snprintf(b, sizeof b, "%ld:%02ld", s / 60, s % 60);
    return b;
}

void drawGuide(const dect2::kaalm::GuideView& g) {
    if (!g.valid) return;
    ImGui::Spacing();
    char over[96];
    if (g.durationSec > 0) std::snprintf(over, sizeof over, "%s / %s  -%s", guideClock(g.elapsedSec).c_str(), guideClock(g.durationSec).c_str(), guideClock(g.remainingSec()).c_str());
    else std::snprintf(over, sizeof over, "%s", guideClock(g.elapsedSec).c_str());
    ImGui::ProgressBar((float)std::max(0.0, std::min(1.0, g.progress())), ImVec2(-1, 0), over);
    if (g.trackCount > 0 && g.trackIndex > 0) ImGui::TextDisabled("Track %d of %d", g.trackIndex, g.trackCount);
    ImGui::TextDisabled("Up next");
    if (g.upcoming.empty()) ImGui::TextDisabled("  (nothing sent yet)");
    int n = 0;
    for (const auto& e : g.upcoming) {
        if (++n > dect2::kaalm::kGuideRing) break;
        if (e.durationSec > 0) ImGui::Text("  %s  %s", e.title.c_str(), guideClock(e.durationSec).c_str());
        else ImGui::Text("  %s", e.title.c_str());
    }
}

bool drawGuideOptions(bool& sendGuide) {
    const bool changed = ImGui::Checkbox("Send the song guide", &sendGuide);
    ImGui::TextDisabled("Receivers show how far the song has got, the time left and the next songs.");
    return changed;
}

}  // namespace kaalapp
