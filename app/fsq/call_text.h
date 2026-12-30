// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The decoded text of the keyboard modes (FSQ, IFKP, MT63, PSK31) with the callsigns in colour.
#pragma once
#include "app.h"
#include "i18n/i18n.h"
#include "dect2/cw/cw_morse.h"
#include <string>

namespace calltext {

inline const ImVec4 kCallCol(1.0f, 0.82f, 0.36f, 1);

// words in a row, callsigns in colour, wrapped at the right edge; a line end starts a new row
inline void richText(const std::string& text, float maxX) {
    const float spaceW = ImGui::CalcTextSize(" ").x;
    const float x0 = ImGui::GetCursorScreenPos().x;
    float x = x0;
    bool first = true, newLine = false;
    size_t i = 0;
    while (i < text.size()) {
        while (i < text.size() && (text[i] == ' ' || text[i] == '\n')) { if (text[i] == '\n') newLine = true; i++; }
        size_t e = i;
        while (e < text.size() && text[e] != ' ' && text[e] != '\n') e++;
        if (e == i) break;
        const std::string w = text.substr(i, e - i);
        const float ww = ImGui::CalcTextSize(w.c_str()).x;
        if (!first) {
            if (newLine || (x + spaceW + ww > maxX && x > x0)) x = x0;
            else { ImGui::SameLine(0, spaceW); x += spaceW; }
        }
        newLine = false;
        if (dect2::cw::isCallsign(w)) ImGui::TextColored(kCallCol, "%s", w.c_str());
        else ImGui::TextUnformatted(tr(w.c_str()));
        x += ww;
        first = false;
        i = e;
    }
    if (first) ImGui::TextUnformatted("");
}

} // namespace calltext
