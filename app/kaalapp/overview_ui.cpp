// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "overview_ui.h"
#include "imgui.h"
#include "stations_ui.h"
#include <algorithm>

namespace kaalapp::overview {

namespace {

constexpr float kWideFrom = 760.f;   // content width from which a row is two lines (name | now and next | progress); narrower: four lines

std::string fit(const std::string& s, float w) {
    return stationsui::ellipsize(s, w, [](const std::string& t) { return ImGui::CalcTextSize(t.c_str()).x; });
}

void text(ImDrawList* dl, float x, float y, ImU32 col, const std::string& s) { dl->AddText(ImVec2(x, y), col, s.c_str()); }

}  // namespace

float rowHeight(float availW) {
    const float line = ImGui::GetTextLineHeight();
    return availW >= kWideFrom ? 2.f * line + 16.f : 4.f * line + 18.f;
}

float overviewHeight(size_t rows, float availW, float maxH) {
    const float head = ImGui::GetTextLineHeightWithSpacing() + 12.f;
    const float want = head + (float)std::max<size_t>(rows, 1) * rowHeight(availW) + 4.f;
    return std::max(head + rowHeight(availW), std::min(want, maxH));
}

Pick drawOverview(const std::vector<Row>& rows, float height) {
    Pick pick;
    ImGui::BeginChild("##overview", ImVec2(0, height), ImGuiChildFlags_Borders);
    ImGui::TextDisabled("On this signal");
    ImGui::SameLine(0, 12);
    ImGui::TextDisabled("%zu channel%s%s", rows.size(), rows.size() == 1 ? "" : "s", rows.size() > 1 ? "  -  click one to listen" : "");
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float availW = ImGui::GetContentRegionAvail().x;
    const bool wide = availW >= kWideFrom;
    const float line = ImGui::GetTextLineHeight(), rh = rowHeight(availW), pad = 8.f;
    const ImU32 cText = ImGui::GetColorU32(ImGuiCol_Text), cDim = ImGui::GetColorU32(ImGuiCol_TextDisabled);
    const ImU32 cAccent = ImGui::GetColorU32(ImGuiCol_PlotHistogram);
    const ImVec4 a = ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram);
    for (size_t i = 0; i < rows.size(); i++) {
        const Row& r = rows[i];
        ImGui::PushID((int)i);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x;
        const float bh = rh - ImGui::GetStyle().ItemSpacing.y;   // the row plus the gap is exactly rowHeight()
        if (ImGui::InvisibleButton("##row", ImVec2(w, bh))) { pick.stationId = r.stationId; pick.slot = r.slot; pick.clicked = true; }
        const bool hov = ImGui::IsItemHovered();
        if (hov) ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        const ImVec2 q(p.x + w, p.y + bh);
        if (r.playing) dl->AddRectFilled(p, q, ImGui::GetColorU32(ImVec4(a.x, a.y, a.z, 0.16f)), 5.f);
        else if (hov) dl->AddRectFilled(p, q, ImGui::GetColorU32(ImGuiCol_FrameBgHovered), 5.f);
        else dl->AddRectFilled(p, q, ImGui::GetColorU32(ImGuiCol_FrameBg), 5.f);
        if (r.playing) dl->AddRectFilled(p, ImVec2(p.x + 3.f, q.y), cAccent, 2.f);

        const float x0 = p.x + pad + 18.f;   // after the dot
        dl->AddCircleFilled(ImVec2(p.x + pad + 5.f, p.y + pad + line * 0.5f), 5.f, r.live ? cAccent : cDim);
        const std::string now = "Now: " + (r.now.empty() ? std::string("(nothing sent yet)") : r.now);
        const std::string next = "Next: " + (r.next.empty() ? std::string(r.hasGuide ? "(nothing announced yet)" : "(not announced)") : r.next);
        const std::string sub = r.where.empty() ? r.bio : (r.bio.empty() ? r.where : r.where + "  -  " + r.bio);
        const char* tag = r.playing ? "Listening" : r.live ? "Click to listen" : "Waiting for it...";
        const ImU32 cTag = r.playing ? cAccent : cDim;
        // the progress bar of the song: elapsed / total and the time left inside it
        auto bar = [&](float bx, float by, float bw) {
            if (!r.hasGuide) { text(dl, bx, by, cDim, fit("No song guide sent", bw)); return; }
            const ImVec2 b0(bx, by), b1(bx + bw, by + line + 2.f);
            dl->AddRectFilled(b0, b1, ImGui::GetColorU32(ImGuiCol_FrameBg), 3.f);
            dl->AddRectFilled(b0, ImVec2(bx + bw * r.progress(), b1.y), ImGui::GetColorU32(ImVec4(a.x, a.y, a.z, 0.75f)), 3.f);
            const std::string t = fit(r.timeText(), bw - 8.f);
            const ImVec2 ts = ImGui::CalcTextSize(t.c_str());
            dl->AddText(ImVec2(bx + (bw - ts.x) * 0.5f, by + 1.f), cText, t.c_str());
        };
        if (wide) {
            const float wA = std::max(170.f, std::min(260.f, w * 0.24f));
            const float wC = std::max(200.f, std::min(300.f, w * 0.27f));
            const float xB = x0 + wA + 10.f, xC = p.x + w - pad - wC;
            const float wB = std::max(60.f, xC - xB - 12.f);
            const float y1 = p.y + pad, y2 = y1 + line + 3.f;
            const std::string cs = r.callsign.empty() ? "" : "  " + r.callsign;
            const std::string nm = fit(r.name, wA - (cs.empty() ? 0.f : ImGui::CalcTextSize(cs.c_str()).x));
            text(dl, x0, y1, cText, nm);
            if (!cs.empty()) text(dl, x0 + ImGui::CalcTextSize(nm.c_str()).x, y1, cDim, cs);
            text(dl, x0, y2, cDim, fit(sub, wA));
            text(dl, xB, y1, cText, fit(now, wB));
            text(dl, xB, y2, cDim, fit(next, wB));
            bar(xC, y1, wC);
            const ImVec2 ts = ImGui::CalcTextSize(tag);
            text(dl, xC + wC - ts.x, y2, cTag, tag);
        } else {
            const float wT = p.x + w - pad - x0;
            float y = p.y + pad;
            const ImVec2 ts = ImGui::CalcTextSize(tag);
            const std::string cs = (r.callsign.empty() ? "" : "  " + r.callsign) + (r.where.empty() ? "" : "  " + r.where);
            const std::string nm = fit(r.name, wT - ts.x - 12.f - (cs.empty() ? 0.f : ImGui::CalcTextSize(cs.c_str()).x));
            text(dl, x0, y, cText, nm);
            if (!cs.empty()) text(dl, x0 + ImGui::CalcTextSize(nm.c_str()).x, y, cDim, cs);
            text(dl, p.x + w - pad - ts.x, y, cTag, tag);
            y += line + 2.f;
            text(dl, x0, y, cText, fit(now, wT));
            y += line + 2.f;
            bar(x0, y, wT);
            y += line + 4.f;
            text(dl, x0, y, cDim, fit(next, wT));
        }
        ImGui::PopID();
    }
    if (rows.empty()) ImGui::TextDisabled("Nothing heard yet. Tune to a signal.");
    ImGui::EndChild();
    return pick;
}

namespace {
constexpr size_t kGuideLines = 8;   // "Up next" titles per card
}

// One card. draw = false only measures. Lines: name, now playing, bar, "Track N of M", "Up next" and its titles.
static float layoutCard(const Row& r, bool draw, ImDrawList* dl, ImVec2 p, float w) {
    const float line = ImGui::GetTextLineHeight() + 3.f, pad = 8.f;
    const ImU32 cText = ImGui::GetColorU32(ImGuiCol_Text), cDim = ImGui::GetColorU32(ImGuiCol_TextDisabled), cAccent = ImGui::GetColorU32(ImGuiCol_PlotHistogram);
    const ImVec4 a = ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram);
    const float x = p.x + pad + 14.f, wT = w - 2.f * pad - 14.f;
    float y = p.y + pad;
    auto put = [&](ImU32 col, const std::string& s) { if (draw) text(dl, x, y, col, fit(s, wT)); y += line; };
    if (draw) dl->AddCircleFilled(ImVec2(p.x + pad + 4.f, y + line * 0.5f - 1.f), 4.5f, r.live ? cAccent : cDim);
    {   // name and callsign, the tag on the right
        const char* tag = r.playing ? "Listening" : r.live ? "Click to listen" : "Waiting for it...";
        if (draw) {
            const ImVec2 ts = ImGui::CalcTextSize(tag);
            const std::string cs = (r.callsign.empty() ? "" : "  " + r.callsign) + (r.where.empty() ? "" : "  " + r.where);
            const std::string nm = fit(r.name, wT - ts.x - 12.f - (cs.empty() ? 0.f : ImGui::CalcTextSize(cs.c_str()).x));
            text(dl, x, y, cText, nm);
            if (!cs.empty()) text(dl, x + ImGui::CalcTextSize(nm.c_str()).x, y, cDim, fit(cs, wT - ImGui::CalcTextSize(nm.c_str()).x - ts.x - 12.f));
            text(dl, p.x + w - pad - ts.x, y, r.playing ? cAccent : cDim, tag);
        }
        y += line;
    }
    put(cText, "Now playing: " + (r.now.empty() ? std::string("(nothing sent yet)") : r.now));
    if (!r.hasGuide) { put(cDim, "No song guide sent"); return y - p.y + pad - 3.f; }
    if (draw) {   // elapsed / total  -remaining
        const ImVec2 b0(x, y), b1(x + wT, y + line - 2.f);
        dl->AddRectFilled(b0, b1, ImGui::GetColorU32(ImGuiCol_FrameBg), 3.f);
        dl->AddRectFilled(b0, ImVec2(x + wT * r.progress(), b1.y), ImGui::GetColorU32(ImVec4(a.x, a.y, a.z, 0.75f)), 3.f);
        const std::string t = fit(r.timeText(), wT - 8.f);
        dl->AddText(ImVec2(x + (wT - ImGui::CalcTextSize(t.c_str()).x) * 0.5f, y), cText, t.c_str());
    }
    y += line + 2.f;
    if (r.trackCount > 0 && r.trackIndex > 0) put(cDim, "Track " + std::to_string(r.trackIndex) + " of " + std::to_string(r.trackCount));
    put(cDim, "Up next");
    if (r.upcoming.empty()) put(cDim, "  (nothing announced yet)");
    size_t n = 0;
    for (const auto& e : r.upcoming) {
        if (++n > kGuideLines) break;
        put(cText, "  " + e.title + (e.durationSec > 0 ? "  " + clockText(e.durationSec) : std::string()));
    }
    return y - p.y + pad - 3.f;
}

float cardHeight(const Row& r) { return layoutCard(r, false, nullptr, ImVec2(0, 0), 100.f); }

Pick drawServices(const std::vector<Row>& rows) {
    Pick pick;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec4 a = ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram);
    bool otherHead = false;
    for (size_t i = 0; i < rows.size(); i++) {
        const Row& r = rows[i];
        if (r.other && !otherHead) { otherHead = true; ImGui::Spacing(); ImGui::SeparatorText("Other stations found"); }
        ImGui::PushID((int)i);
        const float w = ImGui::GetContentRegionAvail().x, h = cardHeight(r);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        if (ImGui::InvisibleButton("##card", ImVec2(w, h))) { pick.stationId = r.stationId; pick.slot = r.slot; pick.clicked = true; }
        const bool hov = ImGui::IsItemHovered();
        if (hov) ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        const ImVec2 q(p.x + w, p.y + h);
        dl->AddRectFilled(p, q, r.playing ? ImGui::GetColorU32(ImVec4(a.x, a.y, a.z, 0.16f)) : hov ? ImGui::GetColorU32(ImGuiCol_FrameBgHovered) : ImGui::GetColorU32(ImGuiCol_FrameBg), 5.f);
        if (r.playing) dl->AddRectFilled(p, ImVec2(p.x + 3.f, q.y), ImGui::GetColorU32(ImGuiCol_PlotHistogram), 2.f);
        layoutCard(r, true, dl, p, w);
        ImGui::PopID();
    }
    if (rows.empty()) ImGui::TextDisabled("Nothing heard yet. Tune to a signal.");
    return pick;
}

}  // namespace kaalapp::overview
