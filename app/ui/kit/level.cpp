// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The level bar of the interface (kit.h: LevelSpec): one solid bar on a quiet track, in the colour of the zone its value is in. The warning and
// error zones show faintly on the track, a thin line holds the highest value of the last moments. The rules are in level_logic.h.
#include "kit.h"
#include "anim.h"
#include "level_logic.h"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <unordered_map>

namespace kit {
namespace {

struct State { level::Follow f; int frame = -1000; double time = 0; };
std::unordered_map<ImGuiID, State> gLevels;

ImVec4 mix(const ImVec4& a, const ImVec4& b, float t) { return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t); }

const level::Follow& follow(ImGuiID id, float frac, const LevelSpec& s) {
    const int f = anim::tick();
    static int swept = 0;
    if (f - swept >= 600) {   // forget the bars that have not been drawn for a while
        swept = f;
        for (auto it = gLevels.begin(); it != gLevels.end();) it = it->second.frame < f - 600 ? gLevels.erase(it) : std::next(it);
    }
    State& st = gLevels[id];
    if (st.frame != f) {
        const bool move = anim::on() && st.frame >= f - 30;   // not drawn lately: at its value at once
        const float target = s.dim ? 0.f : frac;
        st.f.step(target, s.dim ? -1.f : s.peak, s.clip, (float)(ImGui::GetTime() - st.time), move);
        st.time = ImGui::GetTime();
        // a large way to go (the receiver started or stopped) gets smooth frames; the small steps of a running level come with its own frames
        if (move && std::fabs(level::clamp01(target) - st.f.v) > 0.05f) anim::moving();
        st.frame = f;
    }
    return st.f;
}

}   // namespace

void levelBar(ImDrawList* dl, ImGuiID id, ImVec2 p, ImVec2 size, float frac, const LevelSpec& s) {
    const Tokens& k = tokens();
    const level::Follow& f = follow(id, frac, s);
    p.x = std::floor(p.x); p.y = std::floor(p.y);
    const float one = std::max(1.f, std::floor(px(1)));
    const float w = std::max(4 * one, std::floor(size.x)), h = std::max(2 * one, std::floor(size.y)), y1 = p.y + h;
    auto part = [&](float x0, float x1, const ImVec4& c) { if (x1 > x0) dl->AddRectFilled(ImVec2(p.x + x0, p.y), ImVec2(p.x + x1, y1), u32(c)); };
    const ImVec4 track = mix(k.well, k.text, 0.13f), base = s.colour.w > 0 ? s.colour : k.ok;
    const float warnX = level::edge(w, s.warnAt, 3 * one), errX = level::edge(w, s.errorAt, 3 * one);
    part(0, std::min(warnX, errX), track);
    part(warnX, errX, mix(k.well, k.warn, 0.30f));
    part(errX, w, f.clip > 0.f ? k.error : mix(k.well, k.error, 0.36f));
    const int z = level::zone(f.v, s.warnAt, s.errorAt);
    const ImVec4 grey = mix(k.well, k.text, 0.48f);
    const bool low = s.lowAt > 0 && f.v < s.lowAt;                 // too weak to be of use: no colour yet
    const ImVec4 on = z == 2 ? k.error : z == 1 ? k.warn : low ? grey : base;
    const level::Fill l = level::fill(w, f.v);
    const float noise = s.noiseAt > 0 && !z && !low ? std::min(l.whole, std::floor(w * level::clamp01(s.noiseAt))) : 0.f;   // up to here it is noise, not signal
    part(0, noise, grey);
    part(noise, l.whole, on);
    if (l.part > 0.02f && l.whole < w) part(l.whole, l.whole + 1, ImVec4(on.x, on.y, on.z, on.w * l.part));
    if (!s.dim && s.hold && f.peak > 0.01f) {   // the held peak, ahead of the bar
        const float x = std::min(w - 2 * one, std::floor(w * f.peak));
        if (x > l.whole + one) { const int pz = level::zone(f.peak, s.warnAt, s.errorAt); part(x, x + 2 * one, pz == 2 ? k.error : pz == 1 ? k.warn : mix(k.well, k.text, 0.85f)); }
    }
    if (s.ticks > 0 && w >= (float)s.ticks * px(7)) {   // the scale: a short line under each step, where there is room for it
        const ImU32 col = u32(mix(k.well, k.textDim, 0.75f));
        for (int i = 0; i <= s.ticks; i++) {
            const float x = p.x + std::floor((w - one) * (float)i / (float)s.ticks);
            dl->AddRectFilled(ImVec2(x, y1 + one), ImVec2(x + one, y1 + 3 * one), col);
        }
    }
    if (s.mark >= 0.f) {   // a set level: the squelch, the target
        const float x = p.x + std::floor((w - 2 * one) * level::clamp01(s.mark));
        dl->AddRectFilled(ImVec2(x - one, p.y - one), ImVec2(x + 3 * one, p.y + h + one), u32(k.well));
        dl->AddRectFilled(ImVec2(x, p.y - 2 * one), ImVec2(x + 2 * one, p.y + h + 2 * one), u32(s.markColour.w > 0 ? s.markColour : k.warn));
    }
}

void levelItem(const char* id, float frac, ImVec2 size, const LevelSpec& s) {
    if (size.x <= 0) size.x = std::max(px(20), ImGui::GetContentRegionAvail().x + size.x);
    if (size.y <= 0) size.y = px(9);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float row = std::max(size.y, s.rowH);
    ImGui::Dummy(ImVec2(size.x, row));
    if (ImGui::IsItemVisible()) levelBar(ImGui::GetWindowDrawList(), ImGui::GetID(id), ImVec2(p.x, p.y + std::floor((row - size.y) * 0.5f)), size, frac, s);
}

void levelText(const char* id, float frac, ImVec2 size, const char* text, const LevelSpec& s) {
    const Tokens& k = tokens();
    const ImVec2 ts = ImGui::CalcTextSize(text), p = ImGui::GetCursorScreenPos();
    const float ladder = std::floor(px(3)), w = std::max(size.x, ts.x + px(10)), h = std::max(size.y, ts.y + ladder);
    ImGui::Dummy(ImVec2(w, h));
    if (!ImGui::IsItemVisible()) return;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), u32(k.well));
    dl->AddText(ImVec2(p.x + std::floor((w - ts.x) * 0.5f), p.y + std::floor((h - ladder - ts.y) * 0.5f)), u32(s.dim ? k.textDim : k.text), text);
    levelBar(dl, ImGui::GetID(id), ImVec2(p.x, p.y + h - ladder), ImVec2(w, ladder), frac, s);
}

}   // namespace kit
