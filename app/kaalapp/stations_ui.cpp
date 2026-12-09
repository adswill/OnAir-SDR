// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "stations_ui.h"
#include "imgui.h"
#include <algorithm>

namespace stationsui {

namespace {

float textW(const std::string& s) { return ImGui::CalcTextSize(s.c_str()).x; }

ImU32 stateColor(int state, int alpha) { return state == 2 ? IM_COL32(70, 220, 120, alpha) : IM_COL32(90, 150, 255, alpha); }

}  // namespace

void drawBoxes(ImDrawList* dl, const ImVec2& p, float w, float total, double lo, double spanHz, const std::vector<kaalapp::StationView>& v) {
    auto xOf = [&](double hz) { return p.x + w * (float)((hz - lo) / spanHz); };
    const std::vector<int> ord = cardOrder(v);
    int k = 0;
    for (int idx : ord) {
        const kaalapp::StationView& s = v[idx];
        const double bw = boxWidthHz(s.bwHz);
        const float x0 = std::max(p.x, xOf(s.freqHz - bw / 2)), x1 = std::min(p.x + w, xOf(s.freqHz + bw / 2));
        if (x1 <= x0) { k++; continue; }
        dl->AddRectFilled(ImVec2(x0, p.y), ImVec2(x1, p.y + total), stateColor(s.state, s.selected ? 60 : 26));
        dl->AddRect(ImVec2(x0, p.y), ImVec2(x1, p.y + total), stateColor(s.state, s.selected ? 255 : 150), 0.f, 0, s.selected ? 2.f : 1.f);
        const std::string lab = ellipsize(s.name, 150.f, textW);
        const ImVec2 ts = ImGui::CalcTextSize(lab.c_str());
        const float ly = p.y + 4 + (float)(k % 3) * (ts.y + 5);   // staggered so neighbouring labels do not sit on each other
        const float lx = std::max(p.x + 2, std::min(x0 + 3, p.x + w - ts.x - 8));
        dl->AddRectFilled(ImVec2(lx - 2, ly - 1), ImVec2(lx + ts.x + 3, ly + ts.y + 1), IM_COL32(0, 0, 0, s.selected ? 190 : 140), 3.f);
        dl->AddText(ImVec2(lx, ly), s.selected ? IM_COL32(255, 255, 255, 255) : IM_COL32(200, 205, 215, 235), lab.c_str());
        k++;
    }
}

}  // namespace stationsui
