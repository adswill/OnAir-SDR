// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola DTR hop follower screens: a table of the 10 hopsets (active, dwell, hop rate, channels seen, last heard) and a hop map (time against channel,
// coloured by hopset). Receive only; nothing is decoded and voice is never decoded. Only the channel grid is public: simulated signals only.
#include "app.h"
#include "dect2/dtr/dtr_rx.h"
#include "dect2/dtr/dtr_tel.h"
#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <string>

namespace {

int S_view = 0;   // 0 hopsets, 1 hop map

bool live(const App& a) { return a.rx.standard == 913; }   // the engine reports its standard code minus one (engine standard 914)

void kvRow(const App& a, const char* k, const char* fmt, ...) {
    ImGui::TextDisabled("%s", tr(k)); kvColumn(130 * gUi);
    char b[512];
    va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
    ImGui::PushFont(a.mono, 0); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(b); ImGui::PopTextWrapPos(); ImGui::PopFont();
}

ImU32 hopCol(int h) { return ImGui::ColorConvertFloat4ToU32(ImColor::HSV(((h - 1) % 10) / 10.0f, 0.65f, 0.95f)); }

void tableView(const App& a, const dect2::DtrTelemetry& t) {
    if (ImGui::BeginTable("##dtrt", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollX)) {
        ImGui::TableSetupColumn(tr("Hopset")); ImGui::TableSetupColumn(tr("Active")); ImGui::TableSetupColumn(tr("Dwell")); ImGui::TableSetupColumn(tr("Hop rate"));
        ImGui::TableSetupColumn(tr("Channels seen")); ImGui::TableSetupColumn(tr("Last heard")); ImGui::TableSetupColumn(tr("Radio"));
        ImGui::TableHeadersRow();
        for (const dect2::DtrHopsetInfo& h : t.hop) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(hopCol(h.hopset))); ImGui::Text("%d", h.hopset); ImGui::PopStyleColor();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(h.active ? tr("yes") : tr("no"));
            ImGui::TableNextColumn(); if (h.dwellMs > 0) ImGui::Text("%.2f ms", h.dwellMs); else ImGui::TextDisabled("-");
            ImGui::TableNextColumn(); if (h.hopRate > 0) ImGui::Text("%.1f /s", h.hopRate); else ImGui::TextDisabled("-");
            ImGui::TableNextColumn(); ImGui::Text("%d of 50", h.channelsSeen);
            ImGui::TableNextColumn(); if (h.lastHeardAgoSec >= 0) ImGui::Text("%.1f s", h.lastHeardAgoSec); else ImGui::TextDisabled("-");
            ImGui::TableNextColumn(); if (h.group) ImGui::Text("%c%s", 'A' + h.group - 1, h.overlapsOther ? " *" : ""); else ImGui::TextDisabled("-");
        }
        ImGui::EndTable();
    }
    (void)a;
    ImGui::TextDisabled("%s", tr("* heard at the same time as another hopset: a separate radio. The radio ID to hop pattern link is unknown until recordings."));
}

void mapView(const dect2::DtrTelemetry& t) {
    const ImVec2 size(std::max(200.f, ImGui::GetContentRegionAvail().x), std::max(160.f, ImGui::GetContentRegionAvail().y - 24 * gUi));
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, ImVec2(p0.x + size.x, p0.y + size.y), ImGui::GetColorU32(ImGuiCol_ChildBg));
    ImGui::Dummy(size);
    if (t.map.empty()) { ImGui::TextDisabled("%s", tr("no bursts heard yet")); return; }
    const double t1 = t.map.back().tSec + 0.05;
    const double t0 = std::min<double>(t.map.front().tSec, t1 - 1.0);
    int lo = dect2::kDtrChannels, hi = 0;
    for (int m = 0; m < dect2::kDtrChannels; m++) { const double f = dect2::dtrChannelHz(m); if (f >= t.coverLoMhz * 1e6 && f <= t.coverHiMhz * 1e6) { lo = std::min(lo, m); hi = std::max(hi, m); } }
    if (hi <= lo) { lo = 0; hi = dect2::kDtrChannels - 1; }
    for (const dect2::DtrBurstPt& b : t.map) {
        const float x = p0.x + (float)((b.tSec - t0) / (t1 - t0)) * size.x, w = std::max(1.5f, b.durMs * 1e-3f / (float)(t1 - t0) * size.x);
        const float y = p0.y + size.y - (float)(b.ch - lo) / (float)(hi - lo + 1) * size.y;
        dl->AddRectFilled(ImVec2(x, y - 2), ImVec2(x + w, y), hopCol(dect2::dtrHopsetOf(b.ch)));
    }
    ImGui::TextDisabled("%.3f - %.3f MHz, %.1f s", t.coverLoMhz, t.coverHiMhz, t1 - t0);
}

void tab(App& a) {
    subNav("dtv", S_view, {"Hopsets", "Hop map"});
    ImGui::SameLine(0, 12 * gUi);
    ImGui::TextDisabled("%s", tr("Whole span (automatic). Simulated signals only: please send IQ recordings. Voice is not decoded."));
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? tr("starting") : tr("stopped")); return; }
    const dect2::DtrTelemetry& t = a.rx.dtr;
    if (S_view == 0) tableView(a, t); else mapView(t);
}

void list(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? tr("starting") : tr("stopped")); return; }
    for (const dect2::DtrHopsetInfo& h : a.rx.dtr.hop)
        if (h.active) ImGui::Text("%d: %.1f ms, %.1f /s", h.hopset, h.dwellMs, h.hopRate);
    if (!a.rx.dtr.hopsetsActive) ImGui::TextDisabled("%s", tr("no hopset heard yet"));
}

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? tr("starting") : tr("stopped")); return; }
    const dect2::DtrTelemetry& t = a.rx.dtr;
    kvRow(a, "state", "%s", dect2::dtrSummary(t).c_str());
    kvRow(a, "in view", "%.3f - %.3f MHz, %d of 500 channels", t.coverLoMhz, t.coverHiMhz, t.channelsCovered);
    kvRow(a, "bursts", "%llu counted, %llu rejected", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    kvRow(a, "offset", "%.1f kHz from the grid (estimate)", t.freqOffsetHz / 1e3);
    kvRow(a, "input", "%.3f Msps", t.inputRate / 1e6);
    ImGui::Spacing();
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Receive only. Motorola DTR / CLR hop follower: only the channel grid is public, so the dwell and hop rate are measured, not decoded. Tested on simulated signals only."));
    ImGui::PopTextWrapPos();
}

void decoder(App&, bool&) {
    if (resultsClearButton("dtr")) {}
}

void synth(App&, bool&) {
    ImGui::TextDisabled("%s", tr("simulated hopper (an assumption, not the real format)"));
}

void status(App& a) {
    const bool run = a.engine.running(), on = live(a);
    lamp(tr("Hopsets"), !on ? 0 : a.rx.dtr.hopsetsActive ? 1 : 0); flowNext(10 * gUi);
    ImGui::TextDisabled("|"); flowNext(10 * gUi);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", tr("State")); ImGui::SameLine(0, 5 * gUi);
    ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(!on ? (run ? tr("starting") : tr("stopped")) : dect2::dtrSummary(a.rx.dtr).c_str()); ImGui::PopFont();
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = "Motorola DTR";
    if (live(a)) l2 = dect2::dtrSummary(a.rx.dtr);
}

} // namespace

extern const ModeUi kDtrUi;
const ModeUi kDtrUi = {
    .sideTitle = "HOPSETS",
    .tabName = "Hopsets",
    .tabIcon = Ic::Signal,
    .tab = tab,
    .receiver = receiver,
    .list = list,
    .status = status,
    .summary = summary,
    .decoder = decoder,
    .synth = synth,
};
