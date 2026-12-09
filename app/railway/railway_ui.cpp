// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Railway screens: the message log of the KLW (brake pipe pressure) and TDCS (dispatch) modes.
#include "app.h"
#include "dect2/railway/railway_rx.h"
#include "dect2/railway/railway_trend.h"
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using dect2::railway::Message;

int gSelected = 0;

bool dispatchMode(const App& a) { return a.family == dect2::railway::kTdcsFamily; }
bool live(const App& a) { return dect2::railway::matchesMode(a.family, a.rx.standard); }
const dect2::RailwayTelemetry& telemetry(const App& a) { return dispatchMode(a) ? a.rx.tdcs : a.rx.klw; }

// the frame bytes as upper-case hex pairs separated by spaces
std::string hexLine(const std::vector<uint8_t>& raw) {
    std::string out;
    char b[4];
    for (size_t i = 0; i < raw.size(); ++i) {
        std::snprintf(b, sizeof b, "%02X", raw[i]);
        if (i) out += ' ';
        out += b;
    }
    return out;
}

void pressureTrend(const dect2::RailwayTelemetry& t, const Message& m) {
    static dect2::PressureTrends trends;
    static uint64_t builtFor = ~0ull;
    if (t.seq != builtFor) { trends.rebuild(t.messages); builtFor = t.seq; }
    const dect2::PressureRing* ring = trends.find(m);
    if (!ring || ring->size() < 2) return;
    std::vector<float> kpa;
    for (size_t i = 0; i < ring->size(); ++i) kpa.push_back((float)ring->at(i).kpa);   // oldest on the left
    float lo = *std::min_element(kpa.begin(), kpa.end()), hi = *std::max_element(kpa.begin(), kpa.end());
    if (hi - lo < 1.f) { lo -= 0.5f; hi += 0.5f; }
    ImGui::Spacing();
    ImGui::TextUnformatted(tr("Brake pressure trend"));
    ImGui::SameLine();
    ImGui::TextDisabled("(?)");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Brake pipe pressure in kPa of this train, oldest reading on the left"));
    ImGui::PushStyleColor(ImGuiCol_PlotLines, pal::accent());
    ImGui::PlotLines("##klwtrend", kpa.data(), (int)kpa.size(), 0, nullptr, lo, hi, ImVec2(220 * gUi, 40 * gUi));
    ImGui::PopStyleColor();
}

void detail(const App& a, const dect2::RailwayTelemetry& t, const Message& m) {
    ImGui::Spacing();
    ImGui::TextDisabled(tr("Corrected bits: %d"), m.correctedBits);
    if (dispatchMode(a)) {
        ImGui::TextDisabled(tr("Station %u, track %u, actual track %u, driver %u"), m.station, m.track, m.actualTrack, m.driver);
        ImGui::TextDisabled(tr("Weight %u t, length %.1f"), m.weightTonnes, m.length);
        ImGui::TextDisabled(tr("Signal %d, semaphore %d, locomotive role %d"), m.signalType, m.semaphoreType, m.locomotiveRole);
        if (m.kilometerValid) ImGui::TextDisabled("%s", m.increasingMileage ? tr("Increasing mileage") : tr("Decreasing mileage"));
    } else {
        ImGui::TextDisabled(tr("Action code: 0x%02X, reserved: 0x%02X"), m.actionCode, m.commandReserved);
        if (!m.parameter.empty()) ImGui::TextDisabled(tr("Parameter: %s"), m.parameter.c_str());
        if (!m.clockSync.empty()) ImGui::TextDisabled(tr("Clock: %s"), m.clockSync.c_str());
        pressureTrend(t, m);
    }
    ImGui::Spacing();
    ImGui::PushTextWrapPos(0);
    ImGui::TextUnformatted(hexLine(m.raw).c_str());
    ImGui::PopTextWrapPos();
}

void tab(App& a) {
    const bool dispatch = dispatchMode(a);
    if (ImGui::SmallButton(tr("Clear"))) {
        if (dispatch) a.engine.tdcs().clearMessages();
        else a.engine.klw().clearMessages();
    }
    ImGui::SameLine();
    ImGui::TextDisabled("1200 bit/s FFSK, BCH(26,16), CRC-16");
    if (!live(a)) {
        ImGui::TextDisabled("%s", tr("Start the receiver to listen"));
        return;
    }
    const dect2::RailwayTelemetry& t = telemetry(a);
    ImGui::TextDisabled("%s", dect2::railwaySummary(t, dispatch ? "TDCS" : "KLW").c_str());
    ImGui::TextDisabled(tr("%llu messages, %llu sync words, %llu failed checks"), (unsigned long long)t.blocksOk,
                        (unsigned long long)t.blocks, (unsigned long long)t.blocksBad);

    const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable;
    if (ImGui::BeginTable("##railwaylog", 5, flags, ImVec2(0, ImGui::GetContentRegionAvail().y * 0.6f))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn(tr("Train"));
        ImGui::TableSetupColumn(tr("Locomotive"));
        ImGui::TableSetupColumn(dispatch ? tr("Speed km/h") : tr("Action"));
        ImGui::TableSetupColumn(dispatch ? tr("Km post") : tr("Tail ID"));
        ImGui::TableSetupColumn(dispatch ? tr("Cars") : tr("Pressure kPa"));
        ImGui::TableHeadersRow();
        for (size_t i = 0; i < t.messages.size(); ++i) {
            const Message& m = t.messages[i];
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            const std::string label = (m.train.empty() ? std::string("-") : m.train) + "##railrow" + std::to_string(i);
            if (ImGui::Selectable(label.c_str(), gSelected == (int)i, ImGuiSelectableFlags_SpanAllColumns)) gSelected = (int)i;
            ImGui::TableSetColumnIndex(1);
            ImGui::TextUnformatted(m.locomotive.c_str());
            ImGui::TableSetColumnIndex(2);
            if (dispatch) ImGui::Text("%u", m.speedKmh);
            else ImGui::TextUnformatted(tr(m.action.c_str()));
            ImGui::TableSetColumnIndex(3);
            if (dispatch) {
                if (m.kilometerValid) ImGui::Text("%.3f", m.kilometer);
                else ImGui::TextUnformatted(m.testFrame ? tr("Test frame") : "-");
            } else {
                ImGui::TextUnformatted(m.tailId.c_str());
            }
            ImGui::TableSetColumnIndex(4);
            if (dispatch) {
                ImGui::Text("%u", m.carCount);
            } else if (m.pressureKpa >= 0) {
                ImGui::Text("%d", m.pressureKpa);
            } else {
                ImGui::TextUnformatted("-");
            }
        }
        ImGui::EndTable();
    }
    if (t.messages.empty()) return;
    gSelected = std::clamp(gSelected, 0, (int)t.messages.size() - 1);
    detail(a, t, t.messages[(size_t)gSelected]);
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = dispatchMode(a) ? "TDCS" : "KLW";
    if (live(a)) l2 = dect2::railwaySummary(telemetry(a), l1.c_str());
}

ModeUi makeUi(const char* name) {
    ModeUi u;
    u.sideTitle = "MESSAGES";
    u.tabName = name;
    u.tabIcon = Ic::Radio;
    u.tab = tab;
    u.summary = summary;
    return u;
}

} // namespace

extern const ModeUi kKlwUi;
const ModeUi kKlwUi = makeUi("KLW");
extern const ModeUi kTdcsUi;
const ModeUi kTdcsUi = makeUi("TDCS");
