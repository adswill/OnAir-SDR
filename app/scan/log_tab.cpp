// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Log tab of the Scan view: every hit as a row (time, frequency, mode, proof, duration, radio, tags), a search box, a mode filter, the sort
// and Save CSV. Pick a frequency to see its history and an hour-of-day strip. What is shown is decided in core/include/dect2/scan/log_view.h
// (tests/scan/test_scan_logview.cpp).
#include "log_tab.h"
#include "../app.h"
#include "../state/results_export.h"
#include "../ui/kit/kit.h"
#include "../ui/typography.h"
#include "../ui/ui_common.h"
#include "dect2/common/incognito.h"
#include "dect2/scan/log_view.h"
#include "platform/platform.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <ctime>
#include <cstdio>
#include <string>

namespace lv = dect2::scan::logview;

namespace {
// the persistent hit log: JSON lines in the data folder, rotated by size
dect2::scan::HitLogFile& hitFile() {
    static dect2::scan::HitLogFile f{plat::dataDir() + "/scan/hits.jsonl"};
    return f;
}
// the hit index: every hit of the log, in order (the Log tab's lookups by mode and frequency)
dect2::scan::HitIndex& hitIndex() {
    static dect2::scan::HitIndex x;
    return x;
}
dect2::scan::Hit toSessionHit(const dect2::scan::HitRecord& h) {
    dect2::scan::Hit t;
    t.atMs = h.atMs; t.freqHz = h.freqHz; t.mode = h.mode; t.radioId = h.radio; t.proof = h.proof; t.durationMs = h.durationMs;
    return t;
}
}  // namespace

dect2::scan::ScanSession& scanLogSession() {
    static dect2::scan::ScanSession s = [] {   // the hits saved by earlier runs come first
        dect2::scan::ScanSession x;
        for (const dect2::scan::HitRecord& h : hitFile().readAll()) { x.logHit(toSessionHit(h)); hitIndex().add(h); }
        return x;
    }();
    return s;
}

void scanLogHit(const dect2::scan::HitRecord& h) {
    scanLogSession().logHit(toSessionHit(h));   // loads the saved hits on first use, before this one is added
    hitIndex().add(h);
    std::string err;
    if (!hitFile().append(h, err)) std::fprintf(stderr, "scan hit log: %s\n", err.c_str());
}

namespace {
struct Ui {
    char search[64] = "";
    int modeSel = 0;           // 0: all modes, else modes[modeSel - 1]
    int sortSel = 0;           // 0: time, 1: frequency
    bool desc = true;          // newest first / highest first
    double selFreqHz = 0;      // 0: no frequency picked
    std::string note;
} U;

// every saved hit: this session, the index, hits.jsonl and its rotated files; false when a file stays on the disk
bool clearLog() {
    scanLogSession().hits.clear();
    hitIndex().clear();
    const std::string path = hitFile().path;
    bool ok = true;
    for (int n = 0; n <= hitFile().keep; n++) {
        std::error_code ec;
        dect2::saveRemove(n ? dect2::scan::hitLogRotatedName(path, n) : path, ec);
        if (ec) ok = false;
    }
    return ok;
}

std::string timeText(int64_t ms) {
    const time_t t = (time_t)(ms / 1000);
    struct tm l = *localtime(&t);
    char b[24];
    std::strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S", &l);
    return b;
}
// the local offset from UTC in seconds (portable: mktime reads the UTC fields as local time)
int localOffsetSec() {
    const time_t t = time(nullptr);
    struct tm l = *localtime(&t), g = *gmtime(&t);
    g.tm_isdst = l.tm_isdst;
    return (int)difftime(mktime(&l), mktime(&g));
}
std::string radioText(int id) { return id >= 0 ? "R" + std::to_string(id + 1) : "-"; }
std::string durText(int64_t ms) { char b[24]; std::snprintf(b, sizeof b, "%.1f s", ms / 1000.0); return b; }

// the hits per hour of the day, 24 bars with the hour under every 6th
void hourStrip(const lv::HourCounts& h, float w) {
    const kit::Tokens& k = kit::tokens();
    const float hh = kit::px(28);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    int mx = 1;
    for (int c : h) mx = std::max(mx, c);
    const float cw = w / 24.f;
    const float labelH = ImGui::GetTextLineHeight() + kit::px(k.s2);
    dl->AddLine(ImVec2(p.x, p.y + hh), ImVec2(p.x + w, p.y + hh), kit::u32(k.border), kit::px(k.border1));
    for (int i = 0; i < 24; i++) {
        const float bh = hh * (float)h[(size_t)i] / (float)mx;
        if (bh > 0) dl->AddRectFilled(ImVec2(p.x + i * cw + 1, p.y + hh - bh), ImVec2(p.x + (i + 1) * cw - 1, p.y + hh), kit::u32(k.accent));
    }
    ImGui::Dummy(ImVec2(w, hh + labelH));
    for (int i = 0; i < 24; i += 6) {
        char t[8]; std::snprintf(t, sizeof t, "%02d", i);
        dl->AddText(ImVec2(p.x + i * cw, p.y + hh + kit::px(k.s2)), kit::u32(k.textDim), t);
    }
}

void historyPane(App& a, const std::vector<lv::LogRow>& rows, bool rowsNew, int offset) {
    const kit::Tokens& k = kit::tokens();
    static std::vector<int> hist;   // the hits at the picked frequency, looked up again only when that or the log changed
    static double histHz = 0;
    if (rowsNew || histHz != U.selFreqHz) { histHz = U.selFreqHz; hist = lv::historyAt(rows, histHz); }
    ImGui::AlignTextToFramePadding();
    { typo::Scoped m(a.mono); ImGui::Text("%s MHz", lv::freqText(U.selFreqHz).c_str()); }
    ImGui::SameLine(0, kit::px(k.s8));
    ImGui::TextDisabled("%d %s", (int)hist.size(), tr("hits"));
    ImGui::Spacing();
    if (hist.empty()) { kit::emptyState(tr("No hits yet")); return; }
    for (int i : hist) {
        const lv::LogRow& r = rows[(size_t)i];
        typo::Scoped m(a.mono);
        ImGui::TextDisabled("%s", timeText(r.timeMs).c_str());
        ImGui::SameLine(0, kit::px(k.s8));
        ImGui::Text("%s", r.mode.empty() ? tr("unknown") : r.mode.c_str());
        ImGui::SameLine(0, kit::px(k.s8));
        ImGui::TextDisabled("%s", r.proof.c_str());
    }
    ImGui::Spacing();
    ImGui::TextDisabled("%s", tr("Hour of day (local)"));
    hourStrip(lv::hourHistogram(rows, hist, offset), ImGui::GetContentRegionAvail().x);
}
}  // namespace

void logTab(App& a) {
    const kit::Tokens& k = kit::tokens();
    static lv::LogCache log;
    static bool rowsNew = false;   // until the history pane, which is not always shown, has seen them
    const bool changed = log.update(scanLogSession(), U.search, U.modeSel, (lv::SortKey)U.sortSel, U.desc);
    rowsNew |= changed;
    const std::vector<lv::LogRow>& rows = log.rows;
    const std::vector<std::string>& mds = log.modes;
    const std::vector<int>& ix = log.ix;

    // toolbar: search, mode, sort, Save CSV
    ImGui::SetNextItemWidth(kit::px(220));
    ImGui::InputTextWithHint("##logsearch", tr("Search frequency, mode, tag"), U.search, sizeof U.search);
    ImGui::SameLine(0, kit::px(k.s4));
    helpHint("(?)", tr("Type a frequency in MHz, a mode or a tag. Pick a frequency in the list to see its history."));
    std::vector<const char*> modeItems{tr("All modes")};
    for (const std::string& m : mds) modeItems.push_back(m.c_str());
    ImGui::SameLine(0, kit::px(k.s8));
    if (U.modeSel >= (int)modeItems.size()) U.modeSel = 0;
    kit::combo("##logmode", &U.modeSel, modeItems.data(), (int)modeItems.size(), kit::px(140));
    const char* sorts[] = {tr("Time"), tr("Frequency")};
    ImGui::SameLine(0, kit::px(k.s8));
    kit::combo("##logsort", &U.sortSel, sorts, 2, kit::px(120));
    ImGui::SameLine(0, kit::px(k.s4));
    kit::toggleButton(U.desc ? tr("Desc") : tr("Asc"), &U.desc);
    ImGui::SameLine(0, kit::px(k.s8));
    {
        static const auto xTable = [&] { resexp::Table x;
        if (changed) { x = {}; x.cols = {"time_unix", "frequency_hz", "mode", "proof", "duration_ms", "radio", "tags"}; }
        if (changed) for (int i : ix) {
            const lv::LogRow& r = rows[(size_t)i];
            std::string tags;
            for (const std::string& t : r.tags) tags += (tags.empty() ? "" : " ") + t;
            x.add({resexp::num(r.timeMs / 1000.0, 3), resexp::num(r.freqHz, 0), r.mode, r.proof, std::to_string(r.durationMs), radioText(r.radioId), tags}, r.timeMs / 1000.0);
        }
        return x;
        };
        resexp::saveButton(xTable, "scan_log", U.note, "svscanlog");
    }
    ImGui::SameLine(0, kit::px(k.s4));
    ImGui::BeginDisabled(rows.empty());
    if (ImGui::Button(tr("Clear log##scanlog"))) ImGui::OpenPopup("##scanlogclear");
    ImGui::EndDisabled();
    if (ImGui::BeginPopup("##scanlogclear")) {
        ImGui::TextUnformatted(tr("Delete every hit of this log? This cannot be undone."));
        if (ImGui::Button(tr("Clear log##scanlogyes"))) {
            U.note.clear(); U.selFreqHz = 0;
            if (!clearLog()) { char b[160]; std::snprintf(b, sizeof b, tr("could not write %s"), "hits.jsonl"); U.note = b; }
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button(tr("Cancel##scanlogno"))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (!U.note.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", U.note.c_str()); }

    if (rows.empty()) { kit::emptyState(tr("No hits yet")); return; }
    if (ix.empty()) { kit::emptyState(tr("Nothing in this filter")); return; }

    const bool split = U.selFreqHz > 0;
    const float rightW = split ? kit::px(300) : 0.f;
    const float h = ImGui::GetContentRegionAvail().y;
    ImGui::BeginChild("##logleft", ImVec2(split ? ImGui::GetContentRegionAvail().x - rightW - kit::px(k.s8) : 0, h));
    const char* heads[] = {tr("Time"), tr("Frequency"), tr("Mode"), tr("Proof"), tr("Duration"), tr("Radio"), tr("Tags")};
    if (kit::beginTable("##logt", 7, heads)) {
        ImGuiListClipper clip;   // only the rows in sight (they all have the same height)
        clip.Begin((int)ix.size());
        while (clip.Step()) for (int at = clip.DisplayStart; at < clip.DisplayEnd; at++) {
            const int i = ix[(size_t)at];
            const lv::LogRow& r = rows[(size_t)i];
            ImGui::PushID(i);
            ImGui::TableNextRow(0, kit::px(30));
            ImGui::TableSetColumnIndex(0); { typo::Scoped m(a.mono); ImGui::TextDisabled("%s", timeText(r.timeMs).c_str()); }
            ImGui::TableSetColumnIndex(1);
            const bool picked = U.selFreqHz > 0 && std::fabs(U.selFreqHz - r.freqHz) < lv::kSameFreqHz;
            if (ImGui::Selectable(lv::freqText(r.freqHz).c_str(), picked, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap, ImVec2(0, kit::px(26))))
                U.selFreqHz = r.freqHz;
            ImGui::TableSetColumnIndex(2); ImGui::Text("%s", r.mode.empty() ? tr("unknown") : r.mode.c_str());
            ImGui::TableSetColumnIndex(3); { typo::Scoped m(a.mono); ImGui::TextDisabled("%s", r.proof.c_str()); }
            ImGui::TableSetColumnIndex(4); ImGui::TextDisabled("%s", durText(r.durationMs).c_str());
            ImGui::TableSetColumnIndex(5); ImGui::TextDisabled("%s", radioText(r.radioId).c_str());
            ImGui::TableSetColumnIndex(6);
            std::string tags;
            for (const std::string& t : r.tags) tags += (tags.empty() ? "" : " ") + t;
            ImGui::TextDisabled("%s", tr(tags.c_str()));
            ImGui::PopID();
        }
        kit::endTable();
    }
    ImGui::EndChild();
    if (split) {
        ImGui::SameLine(0, kit::px(k.s8));
        ImGui::BeginChild("##logright", ImVec2(rightW, h));
        historyPane(a, rows, rowsNew, localOffsetSec());
        rowsNew = false;
        ImGui::EndChild();
    }
}
