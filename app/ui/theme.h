// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The colour roles used outside the kit: the accent, the status colours, headings. The look itself: palette_data.h, ui2_theme.cpp.
#pragma once
#include "imgui.h"
#include <cmath>
#include "../gfx/plot.h"

// One accent colour for data and highlights; red / amber / green appear only where they mean a status.
namespace pal {
inline ImVec4& accentRef() { static ImVec4 v(79 / 255.f, 151 / 255.f, 212 / 255.f, 1.f); return v; }
inline ImVec4 accent(float a = 1.f) { ImVec4 c = accentRef(); c.w = a; return c; }
inline ImVec4 okGreen() { return ImVec4(90 / 255.f, 164 / 255.f, 105 / 255.f, 1); }
inline ImVec4 warnAmber() { return ImVec4(217 / 255.f, 164 / 255.f, 65 / 255.f, 1); }
inline ImVec4 incognitoFill() { return ImVec4(0.42f, 0.18f, 0.62f, 1); }   // the INCOGNITO badge, white label
inline ImVec4 incognitoLabel() { return ImVec4(1, 1, 1, 1); }
inline ImVec4 badRed() { return ImVec4(224 / 255.f, 86 / 255.f, 76 / 255.f, 1); }
inline ImVec4 onAirFill() { return ImVec4(74 / 255.f, 35 / 255.f, 32 / 255.f, 1); }   // a button while it records or transmits
inline ImVec4 heading() { return ImVec4(0.94f, 0.94f, 0.94f, 1); }   // heading text in panels
inline ImVec4 tvKey(int i) {   // the red, green, yellow and blue key of a TV remote control
    static const ImVec4 c[4] = {ImVec4(200 / 255.f, 48 / 255.f, 44 / 255.f, 1), ImVec4(46 / 255.f, 150 / 255.f, 70 / 255.f, 1), ImVec4(226 / 255.f, 190 / 255.f, 40 / 255.f, 1), ImVec4(44 / 255.f, 104 / 255.f, 204 / 255.f, 1)};
    return c[i & 3];
}
// Reduce motion (Settings > Appearance): pulsing indicators stay steady at their bright value instead of breathing. Set by settingsFrame().
inline bool& reduceMotion() { static bool v = false; return v; }
// a breathing value between lo and 1 at hz cycles per second, or a steady 1 with reduced motion
inline float pulse(double timeSec, float radPerSec, float lo) { return reduceMotion() ? 1.f : lo + (1.f - lo) * (0.5f + 0.5f * (float)std::sin(timeSec * radPerSec)); }
// fills of older code, written as blues and teals: shares of the accent (ui2_theme.cpp loadTheme fills the tones)
inline ImU32* tones() { static ImU32 t[5] = {}; return t; }
inline ImU32 remap(ImU32 c) {
    struct M { ImU32 from; int tone; };
    static const M m[] = {
        {IM_COL32(40, 112, 150, 255), 0}, {IM_COL32(52, 92, 108, 255), 1}, {IM_COL32(24, 106, 166, 255), 2}, {IM_COL32(32, 96, 140, 255), 1},
        {IM_COL32(44, 124, 178, 255), 2}, {IM_COL32(132, 158, 184, 255), 3}, {IM_COL32(115, 184, 209, 255), 4}, {IM_COL32(120, 200, 255, 255), 4},
        {IM_COL32(56, 94, 110, 255), 2}, {IM_COL32(40, 70, 82, 255), 1},
    };
    for (const M& x : m) if (x.from == c) return tones()[x.tone];
    return c;
}
inline ImVec4 grey(float a = 1.f) { return ImVec4(0.58f, 0.60f, 0.62f, a); }
}

// the start: what no later step sets. ui2_theme.cpp applies the look (palette_data.h) on top of it.
inline void applyTheme() {
    ImGui::StyleColorsDark();
    ImGui::GetStyle().WindowPadding = ImVec2(8, 6);
}
