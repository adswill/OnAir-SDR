// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Find AM signals": every AM carrier of the span the radio gives, any band, listed with strength and activity; click to listen; Auto follows the
// strongest active one like a scanner (hang time, priority, lockout). core/src/general/am_find.cpp
#include "app.h"
#include "../ui/typography.h"
#include "dect2/general/am_find.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace {
dect2::AmAutoTune gAuto;
bool gAutoOn = false;
int gRaster = 0;   // 0 the band's own, 1 none, 2 9 kHz, 3 10 kHz, 4 5 kHz, 5 25 kHz, 6 8.33 kHz

double bandRaster(double centre) {
    if (centre >= 118e6 && centre <= 137e6) return 25e3 / 3;
    if (centre < 1.8e6) return 9e3;
    if (centre < 30e6) return 5e3;
    return 0;
}
double rasterFor(double centre) {
    static const double v[] = {-1, 0, 9e3, 10e3, 5e3, 25e3, 25e3 / 3};
    return gRaster == 0 ? bandRaster(centre) : v[std::clamp(gRaster, 1, 6)];
}
bool sameHz(double a, double b) { return std::fabs(a - b) < 600; }

const App* gAutoFor = nullptr;   // the receiver that Auto tunes

std::string joinHz(const std::vector<double>& v) {
    std::string s;
    for (double d : v) s += std::to_string(std::llround(d)) + ",";
    return s;
}
std::vector<double> splitHz(const std::string& s) {
    std::vector<double> v;
    std::stringstream in(s);
    std::string one;
    while (std::getline(in, one, ',')) if (const double d = std::atof(one.c_str()); d > 0) v.push_back(d);
    return v;
}
void load() {
    static bool loaded = false;
    if (loaded) return;
    loaded = true;
    auto& p = plat::prefs();
    gAutoOn = p.getB("amFindAuto", false);
    gRaster = (int)std::clamp(p.getI("amFindRaster", 0), 0L, 6L);
    gAuto.cfg.hangSec = std::clamp(p.getD("amFindHang", gAuto.cfg.hangSec), 1.0, 15.0);
    gAuto.cfg.lockoutHz = splitHz(p.getS("amFindSkip", ""));
    gAuto.cfg.priorityHz = splitHz(p.getS("amFindFirst", ""));
}
}

void amFindTick(App& a) {   // runs every frame, so Auto follows with the panel folded or out of sight
    load();
    if (!gAutoOn || gAutoFor != &a || !a.engine.amFindOn()) return;
    a.engine.setAmFind(true, rasterFor(a.engine.captureCentreHz()));
    std::vector<dect2::AmFound> am;
    for (const auto& r : a.engine.amFindRows()) if (r.kind == dect2::AmFindKind::Am) am.push_back(r);
    const double d = gAuto.step(a.engine.amFindClockSec(), am, generalListenHz(a));
    if (d > 0) generalSetListenHz(a, d);
}

void amFindPanel(App& a) {
    if (!typo::collapsingHeader(trw("Find AM signals"), ImGuiTreeNodeFlags_DefaultOpen)) return;
    load();
    bool on = a.engine.amFindOn();
    if (ImGui::Checkbox(tr("Find AM signals in this span"), &on)) a.engine.setAmFind(on, rasterFor(a.engine.captureCentreHz()));
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Looks for AM signals in everything the radio shows, whatever the width or the band: airband, shortwave, medium wave, CB."));
    if (!on) return;
    a.engine.setAmFind(true, rasterFor(a.engine.captureCentreHz()));
    ImGui::SameLine();
    if (ImGui::Checkbox(tr("Auto"), &gAutoOn)) plat::prefs().setB("amFindAuto", gAutoOn);
    if (gAutoOn) gAutoFor = &a;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Tunes to the strongest AM signal that is on the air now and follows new ones, like a scanner."));
    static const char* rasters[] = {"Raster: the band's own", "Raster: none", "Raster: 9 kHz", "Raster: 10 kHz", "Raster: 5 kHz", "Raster: 25 kHz", "Raster: 8.33 kHz"};
    ImGui::SetNextItemWidth(180 * gUi);
    if (ImGui::BeginCombo("##amfraster", tr(rasters[gRaster]))) {
        for (int i = 0; i < 7; i++) if (ImGui::Selectable(tr(rasters[i]), i == gRaster)) { gRaster = i; plat::prefs().setI("amFindRaster", i); }
        ImGui::EndCombo();
    }
    float hang = (float)gAuto.cfg.hangSec;
    ImGui::SetNextItemWidth(120 * gUi);
    if (ImGui::SliderFloat(tr("Hang time"), &hang, 1, 15, "%.0f s")) gAuto.cfg.hangSec = hang;
    if (ImGui::IsItemDeactivatedAfterEdit()) plat::prefs().setD("amFindHang", gAuto.cfg.hangSec);
    const auto rows = a.engine.amFindRows();
    std::vector<dect2::AmFound> am;
    for (const auto& r : rows) if (r.kind == dect2::AmFindKind::Am) am.push_back(r);
    if (am.empty()) { ImGui::TextDisabled("%s", tr("No AM signal found yet.")); return; }
    if (ImGui::BeginTable("##amfind", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0, 180 * gUi))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("MHz"); ImGui::TableSetupColumn(tr("Strength")); ImGui::TableSetupColumn(tr("State")); ImGui::TableSetupColumn(tr("Last heard"));
        ImGui::TableSetupColumn(""); ImGui::TableSetupColumn("");
        tablew::headersRow();
        const double now = a.engine.amFindClockSec();
        for (const auto& r : am) {
            ImGui::TableNextRow();
            ImGui::PushID((int)(r.hz / 100));
            ImGui::TableNextColumn(); ImGui::Text("%.4f", r.hz / 1e6);
            ImGui::TableNextColumn(); ImGui::Text("%.0f dB", r.snrDb);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(r.continuous ? tr("always on") : r.active ? tr("on the air") : tr("quiet"));
            ImGui::TableNextColumn(); if (r.active) ImGui::TextUnformatted(tr("now")); else ImGui::Text("%.0f s %s", now - r.lastSec, tr("ago"));
            ImGui::TableNextColumn();
            if (ImGui::SmallButton(tr("Listen"))) generalSetListenHz(a, r.hz);
            ImGui::TableNextColumn();
            bool lock = false; for (double l : gAuto.cfg.lockoutHz) if (sameHz(l, r.hz)) lock = true;
            if (ImGui::SmallButton(lock ? tr("Allow") : tr("Skip"))) {
                auto& v = gAuto.cfg.lockoutHz;
                if (lock) v.erase(std::remove_if(v.begin(), v.end(), [&](double l) { return sameHz(l, r.hz); }), v.end()); else v.push_back(r.hz);
                plat::prefs().setS("amFindSkip", joinHz(v));
            }
            ImGui::SameLine();
            bool pr = false; for (double l : gAuto.cfg.priorityHz) if (sameHz(l, r.hz)) pr = true;
            if (ImGui::SmallButton(pr ? tr("Not first") : tr("First"))) {
                auto& v = gAuto.cfg.priorityHz;
                if (pr) v.erase(std::remove_if(v.begin(), v.end(), [&](double l) { return sameHz(l, r.hz); }), v.end()); else v.push_back(r.hz);
                plat::prefs().setS("amFindFirst", joinHz(v));
            }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
}
