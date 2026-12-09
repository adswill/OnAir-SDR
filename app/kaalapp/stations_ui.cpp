// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "stations_ui.h"
#include "../gfx/gfx.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>
#include <map>
#include <memory>

namespace stationsui {

namespace {

float textW(const std::string& s) { return ImGui::CalcTextSize(s.c_str()).x; }

struct Tex { std::unique_ptr<gfx::Image> img; int serial = -1; int w = 0, h = 0; };
std::map<int, Tex>& texs() { static std::map<int, Tex> t; return t; }

// The logo texture of a station, or 0 (none yet).
ImTextureID logoTex(kaalapp::MultiKaalDecoder* dec, gfx::Backend* b, const kaalapp::StationView& s, int& w, int& h) {
    if (!dec || !b || s.logoSerial == 0) return ImTextureID(0);
    Tex& t = texs()[s.id];
    if (t.serial != s.logoSerial) {
        kaalapp::Logo lg;
        if (!dec->logo(s.id, lg) || lg.w <= 0 || lg.h <= 0 || lg.rgba.size() < (size_t)lg.w * lg.h * 4) return ImTextureID(0);
        t.img.reset(b->createImage(lg.w, lg.h, 0xFF000000u));
        if (t.img) t.img->update(0, 0, lg.w, lg.h, reinterpret_cast<const uint32_t*>(lg.rgba.data()));
        t.serial = s.logoSerial; t.w = lg.w; t.h = lg.h;
    }
    w = t.w; h = t.h;
    return t.img ? t.img->texture() : ImTextureID(0);
}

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

StripOut drawStrip(const std::vector<kaalapp::StationView>& v, kaalapp::MultiKaalDecoder* dec, gfx::Backend* backend, float height) {
    StripOut out;
    ImGui::BeginChild("##stations", ImVec2(0, height), false, ImGuiWindowFlags_None);
    const float availW = ImGui::GetContentRegionAvail().x;
    const int cols = gridColumns(availW, kCardW, kGap);
    const std::vector<int> ord = cardOrder(v);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    int n = 0;
    for (int idx : ord) {
        const kaalapp::StationView& s = v[idx];
        const ImVec2 c(o.x + (float)(n % cols) * (kCardW + kGap), o.y + (float)(n / cols) * (kCardH + kGap));
        const ImVec2 e(c.x + kCardW, c.y + kCardH);
        ImGui::PushID(s.id);
        const ImU32 lockCol = stateColor(s.state, 255);
        dl->AddRectFilled(c, e, s.selected ? IM_COL32(30, 40, 62, 255) : IM_COL32(22, 25, 34, 255), 6.f);
        dl->AddRect(c, e, s.selected ? IM_COL32(110, 170, 255, 255) : IM_COL32(60, 66, 84, 255), 6.f, 0, s.selected ? 2.f : 1.f);
        dl->AddRectFilled(ImVec2(c.x, c.y + 8), ImVec2(c.x + 3, e.y - 8), lockCol);
        if (s.warm) dl->AddCircleFilled(ImVec2(e.x - 10, c.y + 10), 4.f, IM_COL32(110, 230, 140, 255));   // warm: a switch to it is heard at once   // the lock colour: blue searching, green locked
        // click anywhere on the card to listen to it (the buttons are on top)
        ImGui::SetCursorScreenPos(c);
        if (ImGui::InvisibleButton("card", ImVec2(kCardW, kCardH))) out.listenId = s.id;
        const bool hovered = ImGui::IsItemHovered();
        // logo, or a placeholder
        const ImVec2 lp(c.x + 10, c.y + 10), lq(lp.x + 56, lp.y + 56);
        int lw = 0, lh = 0;
        if (const ImTextureID t = logoTex(dec, backend, s, lw, lh)) {
            const float sc = std::min(56.f / (float)lw, 56.f / (float)lh), iw = (float)lw * sc, ih = (float)lh * sc;
            dl->AddRectFilled(lp, lq, IM_COL32(10, 11, 16, 255), 4.f);
            dl->AddImage(t, ImVec2(lp.x + (56 - iw) / 2, lp.y + (56 - ih) / 2), ImVec2(lp.x + (56 + iw) / 2, lp.y + (56 + ih) / 2));
        } else {
            dl->AddRectFilled(lp, lq, IM_COL32(34, 38, 52, 255), 4.f);
            const float cx = lp.x + 28, cy = lp.y + 28;   // a small radio-wave mark
            for (int i = 0; i < 5; i++) {
                const float hh = 4.f + (float)((i * 7) % 5) * 5.f;
                dl->AddLine(ImVec2(lp.x + 12 + (float)i * 8, cy - hh), ImVec2(lp.x + 12 + (float)i * 8, cy + hh), IM_COL32(120, 130, 160, 255), 3.f);
            }
            (void)cx;
        }
        const float tx = c.x + 76, tw = kCardW - 76 - 8;
        const std::string name = ellipsize(s.name.empty() ? std::string("KAAL ") + freqText(s.freqHz) : s.name, tw, textW);
        dl->AddText(ImVec2(tx, c.y + 8), IM_COL32(240, 243, 250, 255), name.c_str());
        char fl[64];
        snprintf(fl, sizeof fl, "%s%s%s", s.callsign.c_str(), s.callsign.empty() ? "" : "   ", freqText(s.freqHz).c_str());
        dl->AddText(ImVec2(tx, c.y + 26), IM_COL32(150, 160, 185, 255), fl);
        const std::string& line = s.text;
        if (!line.empty()) dl->AddText(ImVec2(tx, c.y + 44), IM_COL32(200, 205, 215, 255), ellipsize(line, tw, textW).c_str());
        else dl->AddText(ImVec2(tx, c.y + 44), IM_COL32(100, 106, 125, 255), s.state == 2 ? "no text yet" : "searching...");
        if (!s.kind.empty()) dl->AddText(ImVec2(tx, c.y + 64), ImGui::GetColorU32(ImGuiCol_TextDisabled), s.kind.c_str());
        // SNR bar (0 .. 30 dB) and width / state
        const float bx = tx, by = c.y + 64, bw = 40.f;
        const float f = std::max(0.f, std::min(1.f, s.snrDb / 30.f));
        dl->AddRectFilled(ImVec2(bx, by), ImVec2(bx + bw, by + 6), IM_COL32(45, 50, 66, 255), 3.f);
        if (f > 0.f) dl->AddRectFilled(ImVec2(bx, by), ImVec2(bx + bw * f, by + 6), lockCol, 3.f);
        char sn[48];
        snprintf(sn, sizeof sn, "%.0f dB  %.0f kHz", (double)s.snrDb, s.bwHz / 1e3);
        dl->AddText(ImVec2(bx + bw + 8, by - 5), IM_COL32(150, 160, 185, 255), sn);
        // buttons
        const float by2 = c.y + kCardH - 26;
        ImGui::SetCursorScreenPos(ImVec2(tx, by2));
        if (s.selected) {
            ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(40, 110, 70, 255));
            ImGui::SmallButton("Listening");
            ImGui::PopStyleColor();
        } else if (ImGui::SmallButton("Listen")) out.listenId = s.id;
        ImGui::SameLine();
        if (ImGui::SmallButton("Tune to")) out.tuneId = s.id;
        ImGui::PopID();
        if (hovered) {
            ImGui::BeginTooltip();
            ImGui::PushTextWrapPos(360.f);
            ImGui::TextUnformatted(s.name.c_str());
            if (!s.callsign.empty()) ImGui::TextDisabled("%s  %s", s.callsign.c_str(), s.grid.c_str());
            if (!s.text.empty()) ImGui::TextUnformatted(s.text.c_str());
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
        n++;
    }
    ImGui::SetCursorScreenPos(ImVec2(o.x, o.y));
    ImGui::Dummy(ImVec2(availW, (float)gridRows(n, cols) * (kCardH + kGap)));
    ImGui::EndChild();
    return out;
}

}  // namespace stationsui
