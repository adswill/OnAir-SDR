// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The memory scan (the Memories tab of the Scan view): steps through the memories marked for it, tunes and switches mode the way the mode list does (setMode,
// then startReceiver), listens for the dwell time, stops on activity (channel power over the noise in the mode's bandwidth, or the mode's own telemetry
// saying it decodes), holds while active plus a hang time, then moves on. Skip, lockout, a priority entry checked every N seconds, and a log of the hits.
// The state machine is app/scan/scan_list.h.
#include "dect2/common/incognito.h"
#include "../app.h"
#include "../memory/memory_options.h"
#include "../state/results_export.h"
#include "dect2/results/results_io.h"
#include "dect2/common/timecompat.h"
#include "scan_list.h"
#include "scan_marks.h"
#include "scan_view.h"
#include "dect2/engine/retired_modes.h"
#include "dect2/common/u8file.h"
#include <cstring>
#include <ctime>
#include <fstream>
#include <sstream>
#include <type_traits>

namespace {

using scanlist::Entry;
using scanlist::Machine;

struct Hit { time_t wall = 0; double mhz = 0; std::string mode, name, what; float levelDb = 0; double startT = 0, endT = 0; };

struct State {
    bool loaded = false, dirty = false;
    Machine m;
    float thrDb = 8;                 // channel power over noise that counts as activity
    std::vector<Hit> log;
    bool logging = false;            // the last hit is still going on
    uint64_t rxSeq0 = 0, specSeq0 = 0, blocks0 = 0;
    bool haveBlocks0 = false;
    float level = 0;                 // the latest measurement
    bool decoded = false, decodeKnown = false;
    std::string what;
    std::string msg;
    uint64_t hitSeq = 0;
};
State S;

// ---------------------------------------------------------------- modes
const char* const kOrigKey[6] = {"dvb", "atsc", "dab", "atsc3", "isdbt", "fm"};
std::string modeKey(const ModeDef& m) {
    if (m.subId) return m.subId;
    if (m.family >= 0 && m.family < 6) return kOrigKey[m.family];
    if (const ModeTuning* mt = modeTuning(m.family + 2)) return mt->id;
    return std::to_string(m.family);
}
int modeIndex(const std::string& key) {
    const std::string k = dect2::liveModeId(key);   // a 4.0 type entry: its receiver (retired_modes.h)
    for (int i = 0; i < kNumModes; i++) if (modeKey(kModes[i]) == k) return i;
    return -1;
}
const char* modeName(const std::string& key) { const int i = modeIndex(key); return i >= 0 ? kModes[i].name : key.c_str(); }
// ---------------------------------------------------------------- what the mode's telemetry says
template <class T> auto dvOf(const T& t, int) -> decltype(bool(t.dataValid)) { return t.dataValid; }
template <class T> bool dvOf(const T&, long) { return false; }
template <class T> auto hasDv(const T& t, int) -> decltype(bool(t.dataValid), true) { (void)t; return true; }
template <class T> bool hasDv(const T&, long) { return false; }
template <class T> auto okOf(const T& t, int) -> decltype(uint64_t(t.blocksOk)) { return t.blocksOk; }
template <class T> uint64_t okOf(const T&, long) { return 0; }

struct Decode { bool known = false, valid = false; uint64_t blocks = 0; const char* what = ""; };
template <class T> Decode generic(const T& t) { Decode d; d.known = hasDv(t, 0); d.valid = dvOf(t, 0); d.blocks = okOf(t, 0); d.what = "data"; return d; }

Decode decodeOf(App& a, const RxTelemetry& r) {
    Decode d;
    switch (r.standard) {
    case 0: d.known = true; d.valid = r.dataValid; d.blocks = r.dataFrames; d.what = "T2 frames"; return d;
    case 1: d.known = true; d.valid = r.dvbt.fecSync; d.blocks = r.dvbt.packets; d.what = "DVB-T packets"; return d;
    case 2: d.known = true; d.valid = r.atsc.segSync; d.what = "ATSC sync"; return d;
    case 3: d.known = true; d.valid = r.dab.sync; d.what = "DAB sync"; return d;
    case 4: { Atsc3Telemetry t; d.known = true; d.valid = a.engine.atsc3Telemetry(t) && t.locked; d.what = "ATSC 3.0 frames"; return d; }
    case 5: d.known = true; d.valid = r.isdbt.tmccOk; d.what = "TMCC"; return d;
    case 6: d.known = true; d.valid = r.fm.carrier || r.fm.rdsSync; d.what = r.fm.rdsSync ? "RDS" : "FM carrier"; return d;
#define SC_GEN(n, m) case n: return generic(r.m);
    SC_GEN(7, dvbs) SC_GEN(8, dtmb) SC_GEN(9, atv) SC_GEN(10, dmr) SC_GEN(11, drm) SC_GEN(12, adsb) SC_GEN(13, gnss) SC_GEN(14, sonde)
    SC_GEN(15, ais) SC_GEN(16, marine) SC_GEN(17, acars) SC_GEN(18, inmc) SC_GEN(19, aero) SC_GEN(20, iridium) SC_GEN(21, mesh) SC_GEN(22, hdr)
    SC_GEN(23, cdr) SC_GEN(24, pager) SC_GEN(25, packet) SC_GEN(26, hfdig) SC_GEN(27, airband) SC_GEN(28, vdl2) SC_GEN(29, ism) SC_GEN(31, vor)
    SC_GEN(32, m17) SC_GEN(33, cell) SC_GEN(34, dstar) SC_GEN(35, cw) SC_GEN(36, hfdl) SC_GEN(37, psk) SC_GEN(38, js8) SC_GEN(39, nxdn)
    SC_GEN(40, gsmr) SC_GEN(41, dvbc) SC_GEN(44, uplink) SC_GEN(45, orbcomm) SC_GEN(46, dpmr) SC_GEN(47, tetra) SC_GEN(48, mac)
    SC_GEN(50, ale) SC_GEN(51, p25) SC_GEN(52, ble) SC_GEN(55, wifi)
#undef SC_GEN
    default: return d;   // the measuring modes (spectrum explorer, analyser, radio astronomy, sounders, QO-100): power only
    }
}

// ---------------------------------------------------------------- prefs
void load() {
    if (S.loaded) return;
    S.loaded = true;
    plat::Prefs& p = plat::prefs();
    S.m.hangSec = p.getD("scanHang", 3);
    S.m.prioritySec = p.getD("scanPrio", 5);
    S.thrDb = (float)p.getD("scanThr", 8);
    dect2::wideSkipParse(p.getS("scanSkip", ""), S.m.skipHz);   // #971: the skip list (same text as Whole span's)
}
void save(App& a) {
    plat::Prefs& p = plat::prefs();
    p.setD("scanHang", S.m.hangSec); p.setD("scanPrio", S.m.prioritySec); p.setD("scanThr", S.thrDb);
    p.setS("scanSkip", dect2::wideSkipText(S.m.skipHz));
    savePrefs(a);
    S.dirty = false;
}

// ---------------------------------------------------------------- tuning: the path of the mode list (selectMode / setMode) and the Start button
// a group scan: the memory as it was saved (mode, filter, squelch, gains), but not its view: the picture would jump at every step
bool tuneMemory(App& a, const scanlist::Target& t) {
    if (S.m.useBand || t.entry < 0 || t.entry >= (int)S.m.list.size()) return false;
    const unsigned long long id = S.m.list[(size_t)t.entry].memory;
    const dect2::Memory* m = id ? memoryBank().find(id) : nullptr;
    if (!m) return false;
    dect2::Memory c = *m;
    for (const char* k : {"viewSpanMhz", "specDb", "wfDb"}) c.options.erase(k);
    std::string note;
    if (!memoryRecallApp(a, c, true, note)) { a.engine.log("scanner: " + note); return false; }
    if (!a.engine.running()) startReceiver(a);
    return true;
}

void tuneTo(App& a, const scanlist::Target& t) {
    const int mi = modeIndex(t.mode);
    if (mi < 0) { a.engine.log("scanner: unknown mode " + t.mode); return; }
    const ModeDef& md = kModes[mi];
    if (tuneMemory(a, t)) {}
    else if (modeSelected(a, md)) {
        a.freqMhz = t.mhz;
        if (a.engine.running()) { a.tune.centerHz = a.freqMhz * 1e6; retuneDial(a); }
        else startReceiver(a);
    } else {
        if (a.engine.running()) a.engine.stop();
        setMode(a, md.family, subIndexOf(md.subId));
        a.freqMhz = t.mhz;
        startReceiver(a);
    }
    S.rxSeq0 = a.rx.seq; S.specSeq0 = a.spec.seq; S.haveBlocks0 = false;
    S.logging = false;
}

void closeHit(double now) { if (S.logging && !S.log.empty()) S.log.back().endT = now; }

void tick(App& a) {
    if (!S.m.running()) return;
    const double now = glfwGetTime();
    const bool specFresh = a.spec.seq != S.specSeq0 && !a.spec.dbfs.empty();
    const bool rxFresh = a.rx.seq != S.rxSeq0;
    const bool ready = a.engine.running() && (specFresh || rxFresh);
    S.level = specFresh ? (float)occupancyDb(a.spec.dbfs, a.tune.sampleRate / 1e6, a.tune.signalBwMhz()) : 0;
    Decode d;
    if (rxFresh) {
        const int want = engineStd(a) - 1;
        if (a.rx.standard == want || (want < 0 && a.rx.standard <= 1)) d = decodeOf(a, a.rx);
    }
    S.decodeKnown = d.known; S.decoded = d.valid;
    if (d.known && !S.haveBlocks0) { S.blocks0 = d.blocks; S.haveBlocks0 = true; }
    {
        char b[96];
        const uint64_t n = d.blocks >= S.blocks0 ? d.blocks - S.blocks0 : 0;
        if (d.valid && n) snprintf(b, sizeof b, "%s (%llu)", d.what, (unsigned long long)n);
        else if (d.valid) snprintf(b, sizeof b, "%s", d.what);
        else snprintf(b, sizeof b, "%s", tr("signal only"));
        S.what = b;
    }
    const bool active = S.level >= S.thrDb || d.valid;
    const Machine::State before = S.m.state();
    bool retune = S.m.tick(now, ready, active);
    if (S.m.hitStarted()) {
        const scanlist::Target& t = S.m.target();
        Hit h; h.wall = time(nullptr); h.mhz = t.mhz; h.mode = t.mode; h.name = t.name; h.levelDb = S.level; h.what = S.what; h.startT = h.endT = now;
        S.log.push_back(h);
        if (S.log.size() > 500) S.log.erase(S.log.begin());
        S.logging = true; S.hitSeq++;
        char b[160]; snprintf(b, sizeof b, "scanner: activity on %.4f MHz (%s), %.1f dB, %s", t.mhz, modeName(t.mode), S.level, S.what.c_str());
        a.engine.log(b);
    }
    if (S.logging && !S.log.empty() && (before == Machine::Hold || S.m.state() == Machine::Hold)) {
        Hit& h = S.log.back();
        h.levelDb = std::max(h.levelDb, S.level);
        if (S.decoded) h.what = S.what;
        h.endT = now;
    }
    if (retune) { closeHit(now); tuneTo(a, S.m.target()); }
    else if (!S.m.running()) { closeHit(now); S.msg = tr("nothing left to scan"); }
}

void startScan(App& a) {
    if (a.scanner.progress().running) { S.msg = "a channel scan is using the radio: stop it first"; return; }
    if (S.m.start(glfwGetTime())) { S.msg.clear(); tuneTo(a, S.m.target()); }
    else S.msg = tr("the list has nothing to scan (empty, or every entry locked out)");
}

// a tick or a lockout is kept in the memory the row came from, or the next Start scan would forget it
void keepMarks(int row) {
    if (S.m.useBand || row < 0 || row >= (int)S.m.list.size()) return;
    const Entry& e = S.m.list[(size_t)row];
    if (e.memory && scanmarks::write(memoryBank(), e.memory, e.lockout, e.priority)) memoryChanged();
}
void lockoutNow(App& a) {
    const int row = S.m.target().entry;
    const bool more = S.m.lockout(glfwGetTime());
    keepMarks(row);
    if (more) tuneTo(a, S.m.target());
}

// ---------------------------------------------------------------- window
void listTable() {
    const ImGuiTableFlags tf = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
    if (!ImGui::BeginTable("##scanlist", 5, tf, ImVec2(0, 190 * gUi))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("MHz"), 0, 110 * gUi);
    ImGui::TableSetupColumn(tr("Mode"), 0, 150 * gUi);
    ImGui::TableSetupColumn(tr("Name"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn(tr("Priority"), 0, 56 * gUi);
    ImGui::TableSetupColumn(tr("Lockout"), 0, 56 * gUi);
    tablew::headersRow();
    const int at = S.m.running() ? S.m.target().entry : -1;
    for (int i = 0; i < (int)S.m.list.size(); i++) {
        Entry& e = S.m.list[(size_t)i];
        ImGui::PushID(i);
        ImGui::TableNextRow();
        if (i == at) ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ImGui::GetColorU32(pal::accent(0.25f)));
        ImGui::TableNextColumn(); ImGui::Text("%.5f", e.mhz);
        ImGui::TableNextColumn(); ImGui::TextUnformatted(modeName(e.mode));
        ImGui::TableNextColumn(); ImGui::TextUnformatted(e.name.c_str());
        ImGui::TableNextColumn();
        if (ImGui::Checkbox("##p", &e.priority)) {
            if (e.priority) for (int k = 0; k < (int)S.m.list.size(); k++) if (k != i) S.m.list[(size_t)k].priority = false;
            keepMarks(i);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Checked every %.0f s, also while another channel holds (one priority entry)"), S.m.prioritySec);
        ImGui::TableNextColumn(); if (ImGui::Checkbox("##l", &e.lockout)) keepMarks(i);
        ImGui::PopID();
    }
    ImGui::EndTable();
}

void logTable() {
    ImGui::TextDisabled("%s", tr("Hits"));
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Clear##log"))) { S.log.clear(); S.logging = false; }
    ImGui::SameLine();
    {
        static std::string note;
        const auto xTable = [&] { resexp::Table x; x.cols = {"time", "frequency_hz", "mode", "name", "what", "level_db", "duration_s"};
        for (const Hit& h : S.log) {
            char tb[32]; std::tm tmv{}; dect2::localTime(h.wall, &tmv); std::strftime(tb, sizeof tb, "%Y-%m-%d %H:%M:%S", &tmv);
            x.add({tb, resexp::num(h.mhz * 1e6, 0), h.mode, h.name, h.what, resexp::num(h.levelDb, 1), h.endT > h.startT ? resexp::num(h.endT - h.startT, 1) : ""});
        }
        return x;
        };
        resexp::saveButton(xTable, "scanner", note, "svscanner");
        if (!note.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", tr(note.c_str())); }
    }
    const ImGuiTableFlags tf = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
    if (ImGui::BeginTable("##scanlog", 6, tf, ImVec2(0, std::max(120.f * gUi, ImGui::GetContentRegionAvail().y)))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn(tr("Time"), 0, 70 * gUi);
        ImGui::TableSetupColumn(tr("MHz"), 0, 90 * gUi);
        ImGui::TableSetupColumn(tr("Mode"), 0, 120 * gUi);
        ImGui::TableSetupColumn(tr("Level"), 0, 60 * gUi);
        ImGui::TableSetupColumn(tr("For"), 0, 50 * gUi);
        ImGui::TableSetupColumn(tr("Decoded"), ImGuiTableColumnFlags_WidthStretch);
        tablew::headersRow();
        for (int i = (int)S.log.size() - 1; i >= 0; i--) {
            const Hit& h = S.log[i];
            ImGui::TableNextRow();
            char tb[16]; struct tm tmv;
#ifdef _WIN32
            localtime_s(&tmv, &h.wall);
#else
            dect2::localTime(h.wall, &tmv);
#endif
            strftime(tb, sizeof tb, "%H:%M:%S", &tmv);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(tr(tb));
            ImGui::TableNextColumn(); ImGui::Text("%.4f", h.mhz);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(h.name.empty() ? modeName(h.mode) : (std::string(modeName(h.mode)) + " " + h.name).c_str());
            ImGui::TableNextColumn(); ImGui::Text(tr("%.1f dB"), h.levelDb);
            ImGui::TableNextColumn(); ImGui::Text("%.0f s", h.endT - h.startT);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(h.what.c_str());
        }
        ImGui::EndTable();
    }
}

void fill(const std::vector<ScanSeed>& list) {
    S.m.list.clear();
    for (const ScanSeed& q : list) { Entry e; e.mhz = q.mhz; e.mode = q.mode; e.name = q.name; e.dwellSec = q.dwellSec > 0 ? q.dwellSec : 2; e.priority = q.priority; e.lockout = q.lockout; e.memory = q.memory; S.m.list.push_back(e); }
    S.m.useBand = false;
}

}  // namespace

void memoryScanTab(App& a) {
    const bool run = S.m.running();
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Steps through the memories marked 'Include in the memory scan' and stops on activity. A memory with another mode switches the receiver."));
    ImGui::PopTextWrapPos();
    {   // controls
        if (ImGui::Button(tr(run ? "Stop scan" : "Start scan"))) { if (run) { S.m.stop(); closeHit(glfwGetTime()); } else { fill(memoryScanSeeds()); startScan(a); } }
        ImGui::SameLine();
        ImGui::BeginDisabled(!run);
        if (ImGui::Button(tr("Skip"))) { closeHit(glfwGetTime()); if (S.m.skip(glfwGetTime())) tuneTo(a, S.m.target()); }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Move on to the next channel now"));
        ImGui::SameLine();
        if (ImGui::Button(tr("Lockout"))) { closeHit(glfwGetTime()); lockoutNow(a); S.dirty = true; }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Skip this channel from now on"));
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (run) {
            static const char* const kSt[4] = {N_("idle"), N_("listening"), N_("ACTIVE"), N_("hang")};
            const scanlist::Target& t = S.m.target();
            const ImVec4 col = S.m.state() == Machine::Hold ? pal::okGreen() : S.m.state() == Machine::Hang ? pal::warnAmber() : pal::grey();
            ImGui::TextColored(col, tr("%s  %.4f MHz  %s%s%s%s  %.1f dB  %s"), tr(kSt[S.m.state()]), t.mhz, modeName(t.mode), t.name.empty() ? "" : "  ", t.name.c_str(),
                               t.priority ? tr("  (priority)") : "", S.level, S.decodeKnown ? S.what.c_str() : "");
        } else if (!S.msg.empty()) ImGui::TextDisabled("%s", S.msg.c_str());
    }
    {   // settings
        float hang = (float)S.m.hangSec, prio = (float)S.m.prioritySec;
        ImGui::SetNextItemWidth(130 * gUi);
        if (ImGui::SliderFloat("##thr", &S.thrDb, 2, 30, tr("squelch %.0f dB"))) S.dirty = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Channel power over the noise (in the mode's bandwidth) that counts as activity.\nA mode that reports it decodes (sync, frames, data) stops the scan too."));
        ImGui::SameLine(); ImGui::SetNextItemWidth(120 * gUi);
        if (ImGui::SliderFloat("##hang", &hang, 0, 20, tr("hang %.1f s"))) { S.m.hangSec = hang; S.dirty = true; }
        ImGui::SameLine(); ImGui::SetNextItemWidth(140 * gUi);
        if (ImGui::SliderFloat("##prio", &prio, 0, 60, tr(prio > 0 ? "priority every %.0f s" : "priority off"))) { S.m.prioritySec = prio; S.dirty = true; }
    }
    {   // #971: frequencies and ranges no scan stops on (this list, the band scan and the General screen's Scan bar)
        static char buf[512] = "";
        static std::string shown;
        static bool typing = false;   // the list changed elsewhere (the Skip button below) is shown unless the user is typing in the field
        const std::string cur = dect2::wideSkipText(S.m.skipHz);
        if (cur != shown && !typing) { shown = cur; snprintf(buf, sizeof buf, "%s", cur.c_str()); }
        ImGui::SetNextItemWidth(260 * gUi);
        const bool edited = ImGui::InputTextWithHint(tr("Skip (MHz)##scanskip"), "145.5, 446.0-446.2", buf, sizeof buf);
        typing = ImGui::IsItemActive();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Frequencies and ranges in MHz the scan never stops on, separated by commas. Also used by the Scan bar of the General receiver."));
        std::vector<std::pair<double, double>> z;
        if (edited && dect2::wideSkipParse(buf, z)) { S.m.skipHz = z; shown = dect2::wideSkipText(z); S.dirty = true; }
        else if (edited) { ImGui::SameLine(); ImGui::TextColored(pal::warnAmber(), "%s", tr("not a frequency list")); }
        if (run) {
            ImGui::SameLine();
            if (ImGui::SmallButton(tr("Skip this frequency"))) {
                const double hz = std::round(S.m.target().mhz * 1e6);
                S.m.skipHz.emplace_back(hz, hz);
                S.dirty = true;
                closeHit(glfwGetTime());
                if (S.m.skip(glfwGetTime())) tuneTo(a, S.m.target()); else S.msg = tr("nothing left to scan");
            }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Adds the frequency now on to the skip list and moves on"));
        }
        if (!S.m.skipHz.empty()) { ImGui::SameLine(); if (ImGui::SmallButton(tr("Clear##scanskip"))) { S.m.skipHz.clear(); S.dirty = true; } }
    }
    ImGui::Separator();
    if (!run && S.m.list.empty()) fill(memoryScanSeeds());   // what Start would scan
    listTable();
    ImGui::Separator();
    logTable();
}

std::string scanModeKey(const ModeDef& m) { return modeKey(m); }
int scanModeIndex(const std::string& key) { return modeIndex(key); }

void scannerLoadList(App& a, const std::vector<ScanSeed>& list) {
    load();
    if (S.m.running()) { S.m.stop(); closeHit(glfwGetTime()); }
    fill(list);
    startScan(a);
    scanViewOpen(ScanTab::Memories);
}

void scannerFrame(App& a) {
    load();
    tick(a);
    if (S.dirty && !ImGui::IsAnyItemActive()) save(a);
}

// the hit log for the results file (results_ui.cpp): kept until its Clear
std::string scannerResultsSave() { return dect2::results::pack(S.log); }
bool scannerResultsLoad(const std::string& blob) {
    std::vector<Hit> log;
    if (!dect2::results::unpack(blob, log)) return false;
    S.log = std::move(log);
    S.logging = false;
    return true;
}

ScanLive scannerLive() {
    ScanLive l;
    l.running = S.m.running(); l.state = (int)S.m.state(); l.levelDb = S.level; l.hitSeq = S.hitSeq; l.what = S.what;
    if (l.running) { const scanlist::Target& t = S.m.target(); l.mhz = t.mhz; l.mode = t.mode; l.name = t.name; l.priority = t.priority; l.entry = t.entry; }
    return l;
}
void scannerControl(App& a, int what) {
    if (!S.m.running()) return;
    const double now = glfwGetTime();
    closeHit(now);
    if (what == 0) S.m.stop();
    else if (what == 1) { if (S.m.skip(now)) tuneTo(a, S.m.target()); }
    else if (what == 2) lockoutNow(a);
}
const std::vector<std::pair<double, double>>& scannerSkipList() { load(); return S.m.skipHz; }
