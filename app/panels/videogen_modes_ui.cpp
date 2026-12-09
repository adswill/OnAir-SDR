// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The mode selector tab: the link on the left with the best mode for it, and per DVB system the filters and the modes that fit.
#include "../app.h"
#include "../platform/platform.h"
#include "../ui/ui_common.h"
#include "videogen_modes_ui.h"
#include "dect2/common/u8file.h"
#include "dect2/t2/t2profile.h"
#include "dect2/tv/dvb_modes.h"
#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace dect2::vgen;

namespace {

// parameter names and worded values come from the core catalogue; marked here for the translations
[[maybe_unused]] const char* const kCatalogueWords[] = {
    N_("Channel"), N_("FFT"), N_("Carriers"), N_("Guard interval"), N_("Pilot pattern"), N_("Modulation"), N_("Code rate"),
    N_("FEC frame"), N_("Profile"), N_("Pilots"), N_("Roll-off"), N_("Constellation"), N_("Normal"), N_("Extended"), N_("Off"),
    N_("On"), N_("Normal (64 800)"), N_("Short (16 200)"), N_("VL-SNR set 1"), N_("VL-SNR set 2"), N_("In the VL-SNR frame")};

constexpr double kMbpsMin = 0.001, kMbpsMax = 1000, kBwMin = 0.01, kBwMax = 1000, kCnMin = -20, kCnMax = 60;

// why a system has no mode to offer
enum class Why { None, LiteLimits, NoSuchMode, CnTooLow, NoCnFigure, LiteCap, NoRoom };

struct SystemState {
    ModeFilter filter = openFilter();
    std::vector<ModeChoice> list;
    int matching = 0;
    Why why = Why::None;
    double cnNeeded = 0;
};

struct Selector {
    bool followGenerator = true;
    double mbps = 1.3, bwMHz = 8, cnDb = 20;
    SystemState sys[kNumDvbSystems];
    bool loaded = false, stale = true;
    std::string saved;
    double savedAt = 0;
};

bool isT2(DvbSystem s) { return s == DvbSystem::T2 || s == DvbSystem::T2Narrow; }

std::string settingsPath() { return plat::dataDir() + "/videogen_modes.txt"; }

std::string settingsText(const Selector& s) {
    char head[160];
    std::snprintf(head, sizeof head, "gen=%d\nmbps=%.6f\nbw=%.6f\ncn=%.3f\n", s.followGenerator ? 1 : 0, s.mbps, s.bwMHz, s.cnDb);
    std::string out = head;
    for (int i = 0; i < kNumDvbSystems; i++)
        out += std::string("f.") + dvbSystemName((DvbSystem)i) + "=" + filterText((DvbSystem)i, s.sys[i].filter) + "\n";
    return out;
}

void loadSettings(Selector& s) {
    FILE* f = dect2::u8fopen(settingsPath(), "rb");
    if (!f) return;
    char buf[256];
    while (std::fgets(buf, sizeof buf, f)) {
        std::string line = buf;
        while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) line.pop_back();
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = line.substr(0, eq), value = line.substr(eq + 1);
        const double number = std::atof(value.c_str());
        if (key == "gen") s.followGenerator = number != 0;
        else if (key == "mbps") s.mbps = std::clamp(number, kMbpsMin, kMbpsMax);
        else if (key == "bw") s.bwMHz = std::clamp(number, kBwMin, kBwMax);
        else if (key == "cn") s.cnDb = std::clamp(number, kCnMin, kCnMax);
        else
            for (int i = 0; i < kNumDvbSystems; i++)
                if (key == std::string("f.") + dvbSystemName((DvbSystem)i)) filterFromText((DvbSystem)i, value, s.sys[i].filter);
    }
    std::fclose(f);
}

// at most once a second, and only what has changed
void saveSettings(Selector& s) {
    const double now = ImGui::GetTime();
    if (now - s.savedAt < 1.0) return;
    const std::string text = settingsText(s);
    if (text == s.saved) return;
    s.savedAt = now;
    if (FILE* f = dect2::u8fopen(settingsPath(), "wb")) {
        std::fwrite(text.data(), 1, text.size(), f);
        std::fclose(f);
        s.saved = text;
    }
}

void explainEmpty(SystemState& st, DvbSystem system, const LinkInput& link) {
    st.why = Why::NoRoom;
    if (st.matching == 0) {
        st.why = isT2(system) && st.filter[kT2ProfileParam] == 1 ? Why::LiteLimits : Why::NoSuchMode;
        return;
    }
    const double need = link.kbps / 1000;
    bool withCn = false, withoutCn = false, capped = false;
    for (const DvbMode& m : dvbModes(system)) {
        if (!matches(m, st.filter)) continue;
        const dect2::vgen::ModeFit fit = fitMode(m, link);
        const bool narrowEnough = fit.bwMHz <= link.bwMHz * (1 + 1e-9);
        const bool room = narrowEnough && fit.capacityMbps >= need * (1 - 1e-9);
        if (room && m.hasCn) {
            st.cnNeeded = withCn ? std::min(st.cnNeeded, m.cnDb) : m.cnDb;
            withCn = true;
        }
        withoutCn |= room && !m.hasCn;
        capped |= narrowEnough && m.capMbps > 0 && m.capMbps < need && m.rateMbps >= need;
    }
    if (withCn) st.why = Why::CnTooLow;
    else if (withoutCn) st.why = Why::NoCnFigure;
    else if (capped) st.why = Why::LiteCap;
}

void recompute(Selector& s) {
    const LinkInput link{s.mbps * 1000, s.bwMHz, s.cnDb};
    for (int i = 0; i < kNumDvbSystems; i++) {
        const DvbSystem system = (DvbSystem)i;
        SystemState& st = s.sys[i];
        st.list = availableModes(system, st.filter, link);
        st.matching = 0;
        for (const DvbMode& m : dvbModes(system)) st.matching += matches(m, st.filter) ? 1 : 0;
        st.why = Why::None;
        if (st.list.empty()) explainEmpty(st, system, link);
    }
    s.stale = false;
}

void amberText(const char* text) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.65f, 0.2f, 1.f));
    ImGui::TextWrapped("%s", text);
    ImGui::PopStyleColor();
}

// one line of a two-column table about a mode
void row(const char* key, const char* fmt, ...) IM_FMTARGS(2);
void row(const char* key, const char* fmt, ...) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TextDisabled("%s", key);
    ImGui::TableNextColumn();
    va_list args;
    va_start(args, fmt);
    ImGui::TextV(fmt, args);
    va_end(args);
}

void parameterRows(const DvbMode& m) {
    const std::vector<ModeParam>& params = modeParams(m.system);
    for (size_t i = 0; i < params.size(); i++) row(tr(params[i].name), "%s", tr(params[i].values[m.value[i]].c_str()));
}

void modeTooltip(const DvbMode& m) {
    if (!ImGui::IsItemHovered() || !ImGui::BeginTooltip()) return;
    if (ImGui::BeginTable("##tip", 2, ImGuiTableFlags_SizingFixedFit)) {
        parameterRows(m);
        if (isSatellite(m.system)) {
            row(tr("Spectral efficiency"), "%.4f bit/symbol", m.rateMbps);
        } else {
            row(tr("Bitrate"), "%.3f Mbit/s", m.rateMbps);
            if (m.capMbps > 0) row(tr("T2-Lite carries at most"), "%.3f Mbit/s", m.capMbps);
        }
        ImGui::EndTable();
    }
    ImGui::EndTooltip();
}

// returns whether the value changed
bool numberRow(const char* label, const char* id, double& v, const char* fmt, double lo, double hi) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::SameLine(100 * gUi);
    ImGui::SetNextItemWidth(-1);
    const double before = v;
    if (ImGui::InputDouble(id, &v, 0, 0, fmt)) v = std::clamp(v, lo, hi);
    return v != before;
}

void linkColumn(Selector& s, int generatorKbps) {
    helpHint(tr("Link"), tr("Enter what the link has to do. Bitrate is the data to be carried. Bandwidth is the room there is in the "
                            "spectrum. C/N is the carrier-to-noise ratio an analyser reads over the signal's bandwidth."));
    if (s.followGenerator) {
        const double v = std::clamp(generatorKbps / 1000.0, kMbpsMin, kMbpsMax);
        s.stale |= v != s.mbps;
        s.mbps = v;
    }
    ImGui::BeginDisabled(s.followGenerator);
    s.stale |= numberRow(tr("Bitrate"), "##mbps", s.mbps, "%.3f Mbit/s", kMbpsMin, kMbpsMax);
    ImGui::EndDisabled();
    s.stale |= ImGui::Checkbox(tr("The generator's TS mux rate"), &s.followGenerator);
    s.stale |= numberRow(tr("Bandwidth"), "##bw", s.bwMHz, "%.3f MHz", kBwMin, kBwMax);
    s.stale |= numberRow(tr("C/N"), "##cn", s.cnDb, "%.1f dB", kCnMin, kCnMax);
}

void bestMode(const Selector& s) {
    helpHint(tr("Most optimal mode"), tr("The one mode out of all six systems that needs the least bandwidth; between equals, the one "
                                         "with the most C/N margin. The filters of each system apply."));
    const ModeChoice* best = nullptr;
    for (const SystemState& st : s.sys)
        if (!st.list.empty() && (!best || betterChoice(st.list.front(), *best))) best = &st.list.front();
    if (!best) {
        amberText(tr("Nothing fits this link. Allow more bandwidth, ask for a lower bitrate, improve the C/N, or set more "
                     "parameters to Any."));
        return;
    }
    const DvbMode& m = *best->mode;
    const dect2::vgen::ModeFit& fit = best->fit;
    ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "%s", modeName(m).c_str());
    modeTooltip(m);
    if (!ImGui::BeginTable("##best", 2, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg)) return;
    row(tr("System"), "%s", dvbSystemName(m.system));
    parameterRows(m);
    row(tr("Bandwidth"), "%.3f MHz", fit.bwMHz);
    if (isSatellite(m.system)) row(tr("Symbol rate"), "%.3f Msym/s", fit.symbolRate);
    row(isSatellite(m.system) ? tr("Capacity in the bandwidth") : tr("Capacity"), "%.3f Mbit/s", fit.capacityMbps);
    row(tr("C/N needed"), "%.3f dB", m.cnDb);
    row(tr("C/N margin"), "%.3f dB", fit.marginDb);
    ImGui::EndTable();
}

void filterColumn(Selector& s, DvbSystem system) {
    ModeFilter& filter = s.sys[(int)system].filter;
    const std::vector<ModeParam>& params = modeParams(system);
    const bool baseOnly = isT2(system) && filter[kT2ProfileParam] == 0;
    const auto liteRate = [&](int param, int v) { return baseOnly && param == kT2CodeRateParam && !dect2::t2CodeRateAllowed(v, false); };
    bool any = false;
    for (int i = 0; i < (int)params.size(); i++) {
        if (filter[i] >= 0 && liteRate(i, filter[i])) {
            filter[i] = -1;
            s.stale = true;
        }
        any |= filter[i] >= 0;
        const std::vector<std::string>& values = params[i].values;
        ImGui::PushID(i);
        ImGui::SetNextItemWidth(130 * gUi);
        if (ImGui::BeginCombo(tr(params[i].name), filter[i] < 0 ? tr("Any") : tr(values[filter[i]].c_str()))) {
            for (int v = -1; v < (int)values.size(); v++) {
                const bool off = v >= 0 && liteRate(i, v);
                ImGui::BeginDisabled(off);
                if (ImGui::Selectable(v < 0 ? tr("Any") : tr(values[v].c_str()), filter[i] == v) && filter[i] != v) {
                    filter[i] = v;
                    s.stale = true;
                }
                ImGui::EndDisabled();
                if (off && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    wrapTooltip(260 * gUi, tr("Only the T2-Lite profile has this code rate."));
            }
            ImGui::EndCombo();
        }
        ImGui::PopID();
    }
    ImGui::BeginDisabled(!any);
    if (ImGui::SmallButton(tr("All on Any"))) {
        filter = openFilter();
        s.stale = true;
    }
    ImGui::EndDisabled();
}

void emptyReason(const SystemState& st) {
    char buf[256];
    switch (st.why) {
    case Why::LiteLimits:
        amberText(tr("T2-Lite (annex I) has no such mode: it has no 1K or 32K FFT, no PP8, only 16 200 bit frames, no code rate 4/5 "
                     "or 5/6, and no 256-QAM with 2/3 or 3/4."));
        break;
    case Why::NoSuchMode: amberText(tr("No mode has these parameters.")); break;
    case Why::CnTooLow:
        std::snprintf(buf, sizeof buf, tr("The C/N is too low: these parameters need at least %.1f dB."), st.cnNeeded);
        amberText(buf);
        break;
    case Why::NoCnFigure:
        amberText(tr("The standards give no C/N for the modes that would carry this (T2-Lite 1/3 and 2/5), so none is proposed."));
        break;
    case Why::LiteCap: amberText(tr("T2-Lite stops at 4 Mbit/s. Lower the bitrate or use T2-Base.")); break;
    case Why::NoRoom: amberText(tr("No mode with these parameters carries the bitrate within the bandwidth.")); break;
    case Why::None: break;
    }
}

void modeList(const SystemState& st, DvbSystem system) {
    ImGui::Text(tr("Available modes: %d / %d"), (int)st.list.size(), st.matching);
    if (st.list.empty()) {
        emptyReason(st);
        return;
    }
    const bool satellite = isSatellite(system);
    const ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersOuter |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit;
    if (!ImGui::BeginTable("##modes", satellite ? 6 : 5, flags, ImGui::GetContentRegionAvail())) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Mode"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("MHz");
    if (satellite) ImGui::TableSetupColumn("Msym/s");
    ImGui::TableSetupColumn(satellite ? tr("Max Mbit/s") : "Mbit/s");
    ImGui::TableSetupColumn(tr("C/N dB"));
    ImGui::TableSetupColumn(tr("Margin dB"));
    ImGui::TableHeadersRow();
    ImGuiListClipper clipper;
    clipper.Begin((int)st.list.size());
    while (clipper.Step())
        for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; i++) {
            const ModeChoice& c = st.list[i];
            const auto number = [](const char* fmt, double v) {
                ImGui::TableNextColumn();
                ImGui::Text(fmt, v);
            };
            ImGui::TableNextRow();
            if (i == 0) ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ImGui::GetColorU32(ImGuiCol_Header));
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(modeName(*c.mode).c_str());
            modeTooltip(*c.mode);
            number("%.3f", c.fit.bwMHz);
            if (satellite) number("%.3f", c.fit.symbolRate);
            number("%.3f", c.fit.capacityMbps);
            number("%.2f", c.mode->cnDb);
            number("%.2f", c.fit.marginDb);
        }
    ImGui::EndTable();
}

void systemBlock(Selector& s, DvbSystem system) {
    const int rows = std::max((int)modeParams(system).size() + 1, 6);
    const float height = rows * ImGui::GetFrameHeightWithSpacing();
    ImGui::PushID((int)system);
    ImGui::SeparatorText(dvbSystemName(system));
    ImGui::BeginChild("##filters", ImVec2(240 * gUi, height));
    filterColumn(s, system);
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginChild("##list", ImVec2(0, height));
    modeList(s.sys[(int)system], system);
    ImGui::EndChild();
    ImGui::PopID();
}

} // namespace

void dvbModeSelectorTab(int generatorKbps) {
    static Selector s;
    if (!s.loaded) {
        loadSettings(s);
        s.saved = settingsText(s);
        s.loaded = true;
    }

    const float leftWidth = std::min(330 * gUi, ImGui::GetContentRegionAvail().x * 0.35f);
    ImGui::BeginChild("##linkcol", ImVec2(leftWidth, 0));
    linkColumn(s, generatorKbps);
    // before anything that reads the lists
    if (s.stale) recompute(s);
    ImGui::Spacing();
    bestMode(s);
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginChild("##systemcol", ImVec2(0, 0));
    helpHint(tr("Modes per system"),
             tr("Any leaves a parameter open. The lists start with the mode that takes the least bandwidth, then the most C/N margin, "
                "then the most capacity. On satellite the symbol rate is free, so the bandwidth follows the bitrate. The C/N figures "
                "are for an ideal channel with white noise only: keep a few dB in hand. DVB-T2 bitrates do not count the P1 and P2 "
                "symbols or other signalling. T2-Lite carries at most 4 Mbit/s, and its code rates 1/3 and 2/5 have no C/N figure."));
    // a filter changed in one block takes effect from the next frame on, before its list is drawn
    for (int i = 0; i < kNumDvbSystems; i++) {
        if (s.stale) recompute(s);
        systemBlock(s, (DvbSystem)i);
    }
    ImGui::EndChild();
    saveSettings(s);
}
