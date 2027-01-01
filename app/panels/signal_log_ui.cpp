// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The "Heard" tab of the Signals in view window (wide_all_ui.cpp): every signal the whole-band list ever found, also after it went silent, kept on disk
// per receiver (data folder, signals/). Core: dect2/engine/signal_log.h.
#include "../app.h"
#include "../memory/memory_options.h"
#include "../ui/table_widths.h"
#include "dect2/common/incognito.h"
#include "dect2/engine/signal_log.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

using namespace dect2;

namespace {
namespace fs = std::filesystem;

struct LogState {
    SignalLog log;
    bool loaded = false, feeding = false, dirty = false;
    double nextTick = 0, nextSave = 0;
    std::vector<int> rows;        // what the filter leaves, the last heard first
    bool rowsOld = true;
    char filter[96] = "";
    int group = 0;                // SignalGroup
    std::string note;
};
std::map<int, LogState> gLogs;    // one per receiver

fs::path fileOf(int rx) { return fs::path(reinterpret_cast<const char8_t*>((plat::dataDir() + "/signals").c_str())) / ("rx" + std::to_string(rx) + ".txt"); }

LogState& logOf(App& a) {
    LogState& s = gLogs[a.rxId];
    if (!s.loaded) {
        s.loaded = true;
        std::ifstream f(fileOf(a.rxId), std::ios::binary);
        std::stringstream ss;
        ss << f.rdbuf();
        s.log.fromText(ss.str());
    }
    return s;
}

// written beside the old file first: a crash or a full disk leaves the old one
void save(int rx, LogState& s) {
    if (!s.dirty) return;
    const fs::path to = fileOf(rx);
    fs::path tmp = to;
    tmp += ".tmp";
    std::error_code ec;
    fs::create_directories(to.parent_path(), ec);
    bool ok;
    { SaveStream o(tmp, std::ios::binary | std::ios::trunc); o << s.log.toText(); o.flush(); ok = o.good(); }
    if (ok) { saveRename(tmp, to, ec); ok = !ec; }
    if (ok) s.dirty = false;
}

// with fractions: a transmission shorter than a second counts too
double clockSec() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }

std::string timeText(double t) {
    char b[40] = "";
    const std::time_t tt = (std::time_t)t;
    std::tm tmv{};
#ifdef _WIN32
    gmtime_s(&tmv, &tt);
#else
    gmtime_r(&tt, &tmv);
#endif
    std::strftime(b, sizeof b, "%Y-%m-%d %H:%M", &tmv);
    return b;
}
std::string spanText(double s) {
    char b[40];
    if (s < 60) snprintf(b, sizeof b, "%.0f s", s);
    else if (s < 3600) snprintf(b, sizeof b, "%.0f min", s / 60);
    else snprintf(b, sizeof b, "%.1f h", s / 3600);
    return b;
}
std::string csvText(std::string s) {
    if (!s.empty() && std::string("=+-@").find(s[0]) != std::string::npos) s.insert(0, "'");   // text from the air must not run as a formula
    std::string o = "\"";
    for (char c : s) { o += c; if (c == '"') o += c; }
    return o + "\"";
}

std::string saveCsv(const LogState& s) {
    const std::string p = saveFileDialog("signals.csv");
    if (p.empty()) return "";
    SaveStream o(fs::path(reinterpret_cast<const char8_t*>(p.c_str())), std::ios::binary);
    o << "mhz,width_khz,mode,what,first_utc,last_utc,seconds_on_air,times,best_db,last_text\n";
    for (int i : s.rows) {
        const SignalRecord& r = s.log.records()[(size_t)i];
        char b[160];
        snprintf(b, sizeof b, "%.6f,%.1f,", r.absHz / 1e6, r.bandwidthHz / 1e3);
        o << b << csvText(wsKindName(r.kind)) << "," << csvText(r.identity) << "," << timeText(r.first) << "," << timeText(r.last);
        snprintf(b, sizeof b, ",%.0f,%llu,%.1f,", r.onAirSec, (unsigned long long)r.times, r.bestSnrDb);
        o << b << csvText(r.lastText) << "\n";
    }
    o.close();
    return o ? std::string(tr("Saved")) + " " + p : std::string(tr("Could not write the file"));
}

void tuneTo(App& a, double hz) {
    a.freqMhz = hz / 1e6;
    if (a.engine.running()) { a.tune.centerHz = settingsRetuneCentreHz(a); a.engine.retune(a.tune); }
}

}  // namespace

void signalGroupCombo(int& group) {
    const char* const names[] = {tr("All"), tr("Voice"), tr("Radio and TV"), tr("Ships and aircraft"), tr("Data"), tr("Unknown")};   // as SignalGroup
    static_assert(sizeof names / sizeof names[0] == (size_t)SignalGroup::Count);
    ImGui::SetNextItemWidth(170 * gUi);
    ImGui::Combo("##siggroup", &group, names, (int)SignalGroup::Count);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Show only these signals"));
}

bool signalOpenButton(const char* id) {
    const bool hit = ImGui::SmallButton(id);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Tune to this signal in its own mode. The receiver leaves the whole-band list: press Decode everything in view to come back."));
    return hit;
}

std::string signalOpen(App& a, int wsKind, double absHz, double bandwidthHz, const std::string& text) {
    Memory m;
    std::string note;
    if (!signalMemory((WsKind)wsKind, absHz, bandwidthHz, text, m) || memoryModeIndex(m.mode) < 0) return tr("Could not open this mode.");
    if (a.engine.recordingStats().active) return tr("Stop the recording first.");
    a.engine.setWideAll(false);   // one signal from here on: its own screen, its own sample rate
    if (!memoryRecallApp(a, m, true, note)) return note.empty() ? std::string(tr("Could not open this mode.")) : note;
    return "";
}

// every frame, also with the window closed; the work is done four times a second while the whole-band list runs
void signalLogTick(App& a) {
    const bool radio = a.devIdx >= 0 && a.devIdx < (int)a.devices.size() && a.devices[(size_t)a.devIdx].isRadio();   // a recording is not "heard now"
    const bool on = radio && a.engine.wideAll() && a.engine.running();
    if (!on) {
        const auto it = gLogs.find(a.rxId);
        if (it == gLogs.end() || !it->second.feeding) return;
        LogState& s = it->second;
        s.feeding = false;
        s.log.silence();
        s.rowsOld = true;
        save(a.rxId, s);
        return;
    }
    LogState& s = logOf(a);
    s.feeding = true;
    const double now = ImGui::GetTime();
    if (now < s.nextTick) return;
    s.nextTick = now + 0.25;
    if (s.log.update(a.engine.wideAllSession().entries(), clockSec())) s.dirty = s.rowsOld = true;
    if (now >= s.nextSave) { s.nextSave = now + 60; save(a.rxId, s); }
}

void signalLogShutdown() {
    for (auto& kv : gLogs) save(kv.first, kv.second);
}

void signalLogPanel(App& a) {
    LogState& s = logOf(a);
    ImGui::SetNextItemWidth(220 * gUi);
    if (ImGui::InputTextWithHint("##siglogfilter", tr("Search"), s.filter, sizeof s.filter)) s.rowsOld = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Frequency, mode or any part of the text"));
    ImGui::SameLine();
    { const int was = s.group; signalGroupCombo(s.group); if (s.group != was) s.rowsOld = true; }
    const std::vector<SignalRecord>& all = s.log.records();
    if (s.rowsOld) {
        s.rowsOld = false;
        s.rows.clear();
        for (size_t i = 0; i < all.size(); i++) if (signalInGroup(all[i].kind, (SignalGroup)s.group) && signalMatches(all[i], s.filter)) s.rows.push_back((int)i);
        std::stable_sort(s.rows.begin(), s.rows.end(), [&](int x, int y) { return all[(size_t)x].last > all[(size_t)y].last; });
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(s.rows.empty());
    if (ImGui::Button(tr("Save CSV##siglog"))) s.note = saveCsv(s);
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(all.empty());
    if (ImGui::Button(tr("Clear log##siglog"))) ImGui::OpenPopup("##siglogclear");
    ImGui::EndDisabled();
    if (ImGui::BeginPopup("##siglogclear")) {
        ImGui::TextUnformatted(tr("Delete every signal of this log? This cannot be undone."));
        if (ImGui::Button(tr("Clear log##siglogyes"))) { s.log.clear(); s.dirty = s.rowsOld = true; save(a.rxId, s); ImGui::CloseCurrentPopup(); }
        ImGui::SameLine();
        if (ImGui::Button(tr("Cancel##siglogno"))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (s.rowsOld) return;   // just cleared: the rows are made again in the next frame
    ImGui::SameLine();
    ImGui::TextDisabled(tr("%d of %d signals"), (int)s.rows.size(), (int)all.size());
    if (!s.note.empty()) ImGui::TextDisabled("%s", s.note.c_str());
    if (all.empty()) { ImGui::TextDisabled("%s", tr("Every signal found while everything in view is decoded stays here, also after it went silent.")); return; }
    if (!ImGui::BeginTable("##siglog_tbl", 9, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_BordersInnerV)) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("MHz"), ImGuiTableColumnFlags_None, 1.1f);
    ImGui::TableSetupColumn(tr("Mode"), ImGuiTableColumnFlags_None, 1.1f);
    ImGui::TableSetupColumn(tr("What"), ImGuiTableColumnFlags_None, 1.8f);
    ImGui::TableSetupColumn(tr("Last text"), ImGuiTableColumnFlags_None, 2.6f);
    ImGui::TableSetupColumn(tr("First heard"), ImGuiTableColumnFlags_None, 1.5f);
    ImGui::TableSetupColumn(tr("Last heard"), ImGuiTableColumnFlags_None, 1.5f);
    ImGui::TableSetupColumn(tr("Time on air"), ImGuiTableColumnFlags_None, 1.0f);
    ImGui::TableSetupColumn("dB", ImGuiTableColumnFlags_WidthFixed, 40 * gUi);
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 104 * gUi);
    tablew::headersRow();
    ImGuiListClipper clip;
    clip.Begin((int)s.rows.size());
    double go = 0;
    int open = -1;
    while (clip.Step()) for (int n = clip.DisplayStart; n < clip.DisplayEnd; n++) {
        const SignalRecord& r = all[(size_t)s.rows[(size_t)n]];
        ImGui::PushID(s.rows[(size_t)n]);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::Text("%.4f", r.absHz / 1e6);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(r.kind == WsKind::Unknown || r.kind == WsKind::NoDecoder ? tr("unknown") : wsKindName(r.kind));
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(r.identity.c_str());
        if (!r.identity.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", r.identity.c_str());
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(r.lastText.c_str());
        if (!r.lastText.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", r.lastText.c_str());
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(timeText(r.first).c_str());
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("UTC");
        ImGui::TableNextColumn();
        if (r.active) ImGui::TextColored(pal::okGreen(), "%s", tr("on the air"));
        else { ImGui::TextUnformatted(timeText(r.last).c_str()); if (ImGui::IsItemHovered()) ImGui::SetTooltip("UTC"); }
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(spanText(r.onAirSec).c_str());
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Transmissions: %llu"), (unsigned long long)r.times);
        ImGui::TableNextColumn();
        ImGui::Text("%.0f", r.bestSnrDb);
        ImGui::TableNextColumn();
        if (ImGui::SmallButton(tr("Tune##siglog"))) go = r.absHz;
        if (r.kind != WsKind::Unknown && r.kind != WsKind::NoDecoder) {
            ImGui::SameLine(0, 3 * gUi);
            if (signalOpenButton(tr("Open##siglog"))) open = s.rows[(size_t)n];
        }
        ImGui::PopID();
    }
    ImGui::EndTable();
    if (go > 0) tuneTo(a, go);
    if (open >= 0) { const SignalRecord r = all[(size_t)open]; s.note = signalOpen(a, (int)r.kind, r.absHz, r.bandwidthHz, r.identity + " " + r.lastText); }
}
