// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "rx_view.h"
#include "settings.h"
#include "stations_ui.h"
#include "../gfx/waterfall.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace rxview {

Out draw(const In& in) {
    Out out;
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float w = std::max(100.f, avail.x), total = std::max(160.f, in.height);
    const float specH = std::floor(total * 0.32f), wfH = total - specH;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const double lo = in.centreHz - in.spanHz / 2;
    auto xOf = [&](double hz) { return p.x + w * (float)((hz - lo) / in.spanHz); };

    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + specH), IM_COL32(12, 14, 20, 255), 4.f, ImDrawFlags_RoundCornersTop);
    const std::vector<float>* sp = in.spec;
    if (sp && sp->size() > 1) {
        const float rng = std::max(1.f, in.maxDb - in.minDb);
        static std::vector<ImVec2> pts;   // kept between frames: no allocation per frame
        pts.resize(sp->size());
        for (size_t i = 0; i < sp->size(); i++) {
            const float v = std::min(1.f, std::max(0.f, ((*sp)[i] - in.minDb) / rng));
            pts[i] = ImVec2(p.x + w * (float)i / (float)(sp->size() - 1), p.y + specH * (1.f - v));
        }
        dl->AddPolyline(pts.data(), (int)pts.size(), IM_COL32(90, 220, 140, 255), 0, 1.5f);
    }
    const ImVec2 wp(p.x, p.y + specH);
    dl->AddRectFilled(wp, ImVec2(wp.x + w, wp.y + wfH), IM_COL32(0, 0, 0, 255), 4.f, ImDrawFlags_RoundCornersBottom);
    Waterfall* wf = in.wf;
    if (wf && wf->img && wf->filled > 0) {
        const float H = (float)Waterfall::H;
        const int a = wf->writeRow;   // the newest row is at writeRow, older ones follow and wrap
        const float h1 = wfH * (float)(Waterfall::H - a) / H;
        dl->AddImage(wf->img->texture(), wp, ImVec2(wp.x + w, wp.y + h1), ImVec2(0, a / H), ImVec2(1, 1));
        if (a > 0) dl->AddImage(wf->img->texture(), ImVec2(wp.x, wp.y + h1), ImVec2(wp.x + w, wp.y + wfH), ImVec2(0, 0), ImVec2(1, a / H));
    }

    // the tuned capture box: blue while searching, green when locked, grey with no input. The signal may lie anywhere inside it.
    ImU32 fill = IM_COL32(70, 130, 230, 46), edge = IM_COL32(110, 170, 255, 230);
    if (in.state == 2) { fill = IM_COL32(60, 210, 120, 52); edge = IM_COL32(90, 235, 140, 240); }
    else if (in.state == 0) { fill = IM_COL32(150, 150, 150, 30); edge = IM_COL32(170, 170, 170, 160); }
    const bool multi = in.stations && !in.stations->empty();
    const float x0 = std::max(p.x, xOf(in.centreHz - in.boxHz / 2)), x1 = std::min(p.x + w, xOf(in.centreHz + in.boxHz / 2));
    if (multi) stationsui::drawBoxes(dl, p, w, total, lo, in.spanHz, *in.stations);
    if (x1 > x0 && !multi) {
        dl->AddRectFilled(ImVec2(x0, p.y), ImVec2(x1, p.y + total), fill);
        dl->AddRect(ImVec2(x0, p.y), ImVec2(x1, p.y + total), edge, 0.f, 0, 1.5f);
    }
    {   // where the signal really is: the receiver's carrier offset from the box centre
        const float cx = xOf(signalPosHz(in.centreHz, in.cfoHz));
        const float sx0 = xOf(in.centreHz + in.cfoHz - in.bwHz / 2), sx1 = xOf(in.centreHz + in.cfoHz + in.bwHz / 2);
        if (!multi && in.state == 2 && cx >= p.x && cx <= p.x + w) {
            dl->AddRectFilled(ImVec2(std::max(p.x, sx0), p.y + total - 5), ImVec2(std::min(p.x + w, sx1), p.y + total), IM_COL32(255, 220, 90, 200));
            dl->AddLine(ImVec2(cx, p.y), ImVec2(cx, p.y + total), IM_COL32(255, 220, 90, 255), 1.5f);
            dl->AddTriangleFilled(ImVec2(cx - 5, p.y), ImVec2(cx + 5, p.y), ImVec2(cx, p.y + 8), IM_COL32(255, 220, 90, 255));
        }
    }
    char lab[96];
    snprintf(lab, sizeof lab, "span %.0f kHz   box %.0f kHz (signal %.0f kHz)", in.spanHz / 1e3, in.boxHz / 1e3, in.bwHz / 1e3);
    dl->AddText(ImVec2(p.x + 6, p.y + total - 16), IM_COL32(190, 195, 200, 255), lab);

    ImGui::SetCursorScreenPos(p);
    ImGui::InvisibleButton("##specwf", ImVec2(w, total), ImGuiButtonFlags_MouseButtonLeft);
    if (ImGui::IsItemHovered()) {
        const ImVec2 m = ImGui::GetIO().MousePos;
        const double hz = lo + in.spanHz * (double)((m.x - p.x) / w);
        const Box gb = ghostBox(hz, in.boxHz);   // what a click would tune: a semi-transparent copy of the box, centred on the cursor
        const float gx0 = std::max(p.x, xOf(gb.lo)), gx1 = std::min(p.x + w, xOf(gb.hi));
        if (gx1 > gx0) {
            dl->AddRectFilled(ImVec2(gx0, p.y), ImVec2(gx1, p.y + total), IM_COL32(255, 255, 255, 28));
            dl->AddRect(ImVec2(gx0, p.y), ImVec2(gx1, p.y + total), IM_COL32(255, 255, 255, 120), 0.f, 0, 1.f);
        }
        dl->AddLine(ImVec2(m.x, p.y), ImVec2(m.x, p.y + total), IM_COL32(255, 255, 255, 120));
        char t[48];
        snprintf(t, sizeof t, "%.4f MHz", gb.centre / 1e6);
        const ImVec2 ts = ImGui::CalcTextSize(t);
        const float tx = std::min(m.x + 10.f, p.x + w - ts.x - 8.f);
        dl->AddRectFilled(ImVec2(tx - 3, p.y + specH - ts.y - 6), ImVec2(tx + ts.x + 3, p.y + specH - 2), IM_COL32(0, 0, 0, 170), 3.f);
        dl->AddText(ImVec2(tx, p.y + specH - ts.y - 4), IM_COL32(255, 255, 255, 255), t);
        const int hit = multi ? stationsui::hitStation(*in.stations, hz) : -1;
        if (hit >= 0) {
            if (ImGui::IsMouseClicked(0)) out.pickId = hit;
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        } else if (ImGui::IsMouseClicked(0)) {
            out.tune = true; out.newHz = exactHz(hz);
        }
        const float wh = ImGui::GetIO().MouseWheel;
        if (wh != 0.f) {
            static const double kSteps[] = {0.1e3, 0.5e3, 1e3, 2.5e3, 5e3, 6.25e3, 10e3, 12.5e3, 25e3, 50e3, 100e3};
            const int n = (int)(sizeof kSteps / sizeof *kSteps);
            int cur = 0;
            for (int i = 0; i < n; i++) if (kSteps[i] <= in.stepHz + 1) cur = i;
            cur = std::max(0, std::min(n - 1, cur + (wh > 0 ? 1 : -1)));
            out.stepChanged = true; out.newStepHz = kSteps[cur];
        }
    }
    if (ImGui::IsItemActive() && ImGui::IsMouseDown(0) && !ImGui::IsMouseClicked(0)) {   // dragging along the spectrum tunes continuously
        const ImVec2 m = ImGui::GetIO().MousePos;
        out.tune = true; out.newHz = exactHz(lo + in.spanHz * (double)((m.x - p.x) / w));
    }
    return out;
}

}  // namespace rxview
