// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DMR screens: the two time slots and the call log, the symbol plots, the receiver counters and the options of the test signal.
#include "dect2/dmr/dmr_fleet.h"
#include "call_filter.h"
#include "ui/kit/export.h"
#include "app.h"
#include "ease/ease_ui.h"
#include "ui/voice_why_ui.h"
#include "dect2/voice/voice_why_modes.h"
#include "ui/kit/session_list.h"
#include "ui/kit/mode_frame.h"
#include "ui/ui_common.h"
#include "dmr_map.h"
#include "dmr_csv_pump.h"
#include "dect2/dmr/dmr_csv.h"
#include <cstring>
#include <ctime>
#include "dect2/trunkpool/tg_activity.h"
#include "dect2/dmr/dmr_ambe.h"
#include "../codec/speech_codec_ui.h"
#include "../voice/voice_monitor_ui.h"
#include "../voice/radioid_ui.h"
#include "../voice/tgdir_ui.h"
#include "../voice/watch_ui.h"
#include "dect2/codec/codec_registry.h"
#include "dect2/dmr/dmr_proto.h"
#include "dect2/dmr/dmr_tgfreq.h"
#include "dect2/common/incognito.h"
#include <filesystem>
#include <algorithm>
#include <cmath>
#include <deque>

namespace {

struct State {
    bool wasRunning = false;
    int listenSlot = 0;              // 0 first heard, 1, 2
    bool slotLoaded = false;
    int view = 0;                    // 0 calls, 1 map, 2 table
    uint64_t lastSeq = 0;
    std::deque<float> snr, ber;      // a point per report (about four a second)
    dect2::DmrTgFreqLog tgFreq;      // #892: talkgroup / frequency / slot, kept until Clear
    std::string tgFreqNote;
};
State S;

bool live(const App& a) { return a.rx.standard == 10; }

const ImVec4 kDim(0.62f, 0.65f, 0.68f, 1);

void loadSlot() {
    if (S.slotLoaded) return;
    S.slotLoaded = true;
    S.listenSlot = (int)std::clamp(plat::prefs().getI("dmrListenSlot", 0), 0L, 2L);
}

void tick(App& a) {
    loadSlot();
    watchui::tick(a);
    const bool run = a.engine.running();
    radioidui::tick(dect2::RadioIdKind::Dmr);
    if (live(a)) appcodec::voiceCodecTick("ambe2");   // the user's codec plug-in, loaded whichever tab is shown
    if (run) {
        a.engine.dmr().setVolume(a.volume);   // AMBE+2 through the codec plug-in or mbelib when present
        a.engine.dmr().setListenSlot(S.listenSlot);
        a.engine.dmr().setMuted(a.muted);
    }
    if (run && !S.wasRunning) { S.snr.clear(); S.ber.clear(); }
    S.wasRunning = run;
    if (live(a) && a.rx.seq != S.lastSeq) {
        S.lastSeq = a.rx.seq;
        const DmrTelemetry& t = a.rx.dmr;
        S.tgFreq.add(t.callLog, wideActive(a) ? radioCenterMhz(a) * 1e6 : a.freqMhz * 1e6, (int64_t)time(nullptr));
        if (t.dataValid) {
            S.snr.push_back(t.snrDb); if (S.snr.size() > 240) S.snr.pop_front();
            S.ber.push_back(t.ber * 100.f); if (S.ber.size() > 240) S.ber.pop_front();
        }
    }
}

// ---------------------------------------------------------------- text helpers

std::string clockText(double sec) {
    const int s = (int)std::max(0.0, sec);
    char b[24]; snprintf(b, sizeof b, "%d:%02d", s / 60, s % 60);
    return b;
}

const char* kindName(int k) { return dect2::dmrcsv::kindName(k); }

// #949: radio IDs and talkgroups also as Tier III fleet numbers ("328-20-223 (1048600)"), for networks whose radios are programmed that way
bool& fleetIds() { static bool on = plat::prefs().getB("dmr.fleetIds", false); return on; }
std::string withFleet(uint32_t id, bool group) {
    char b[48];
    const std::string f = fleetIds() ? dect2::dmrFleetText(id, group) : std::string();
    if (f.empty()) snprintf(b, sizeof b, "%u", id); else snprintf(b, sizeof b, "%s (%u)", f.c_str(), id);
    return b;
}

std::string idText(uint32_t id, bool known) {
    if (!known || id == 0) return "-";
    char b[48]; snprintf(b, sizeof b, "%s", withFleet(id, false).c_str());
    return radioidui::withName(dect2::RadioIdKind::Dmr, b, id);   // "1234567  W1ABC Joe Smith" when a radio ID list is loaded
}

// the target of a call: a talkgroup number for group calls
std::string targetText(const DmrCall& c) {
    if (!c.idsKnown || c.dst == 0) return "-";
    if (c.kind == 2 || c.dst == 0xFFFFFF) return "all";
    char b[64]; snprintf(b, sizeof b, c.kind == 0 ? "TG %s" : "%s", withFleet(c.dst, c.kind == 0).c_str());
    return c.kind == 0 ? tgdirui::withName(dect2::TgKind::Dmr, b, c.dst) : std::string(b);   // the talkgroup directory's name beside the number
}

// Voice frames come three to a 60 ms burst, so one is 20 ms: the length of a call that is still going on
double duration(const DmrCall& c) { return c.active ? c.voiceFrames * 0.02 : std::max(0.0, c.endSec - c.startSec); }

std::string flagsText(const DmrCall& c) {
    std::string f;
    auto add = [&](const char* s) { if (!f.empty()) f += ' '; f += s; };
    if (c.emergency) add("EMERG");
    if (c.privacy) add("ENC");
    if (c.lateEntry) add("LATE");
    if (!c.active && c.kind <= 2 && !c.terminated) add("NOEND");
    return f.empty() ? "-" : f;
}

// newest first, calls that are still going on at the top
std::vector<const DmrCall*> sortedCalls(const DmrTelemetry& t) {
    std::vector<const DmrCall*> v;
    for (const auto& c : t.callLog) v.push_back(&c);
    std::stable_sort(v.begin(), v.end(), [](const DmrCall* x, const DmrCall* y) {
        if (x->active != y->active) return x->active;
        return x->startSec > y->startSec;
    });
    return v;
}

void mono(const App& a, const std::string& s) { ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(tr(s.c_str())); ImGui::PopFont(); }

// ---------------------------------------------------------------- the Calls tab

ImU32 stateColour(int st) {
    switch (st) {
    case 1: return IM_COL32(60, 140, 80, 255);     // voice
    case 2: return IM_COL32(60, 110, 170, 255);    // data
    case 3: return IM_COL32(70, 74, 78, 255);      // idle
    case 4: return IM_COL32(170, 125, 45, 255);    // control
    default: return IM_COL32(40, 42, 45, 255);
    }
}

#ifndef N_
#define N_(s) s   // marks a text for the translation catalogs (as ui/learn_logic.h)
#endif
// DmrSlot::keyNote in the user's language (the texts dmr_rx.cpp sets, listed here for the translation catalogs)
static const char* keyNoteText(const char* note) {
    static const char* const kNotes[] = {
        N_("Encrypted: your DMR keys have another key ID"),
        N_("Encrypted: no RC4 key of yours fits this call"),
        N_("Encrypted: waiting for the key ID, several of your keys fit"),
        N_("Encrypted: OnAir cannot decrypt this method"),
        N_("Encrypted: waiting for the start value of the call"),
        N_("Encrypted (basic privacy): enter the key number of this system in Voice keys"),
        N_("Encrypted (basic privacy): several of your keys fit, set the talkgroup of each"),
    };
    for (const char* n : kNotes) if (!std::strcmp(n, note)) return tr(n);
    return note;
}

void slotCard(const App& a, int idx, float w, float h) {
    const DmrTelemetry& t = a.rx.dmr;
    const bool on = live(a);
    const DmrSlot& s = t.slot[idx];
    static const char* sn[5] = {"no signal", "voice", "data", "idle", "control"};
    char id[24]; snprintf(id, sizeof id, "##slot%d", idx + 1);
    ImGui::BeginChild(id, ImVec2(w, h), ImGuiChildFlags_Borders);   // the parts of a line that do not fit go on the next one; the card scrolls when it is short
    const bool act = on && s.active;
    const int st = act ? s.state % 5 : 0;
    ImGui::AlignTextToFramePadding();
    ImGui::Text(tr("Slot %d"), idx + 1);
    ImGui::SameLine(0, 10 * gUi);
    {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float tw = tagAt(ImGui::GetWindowDrawList(), ImVec2(p.x, p.y + 2), on ? sn[st] : "stopped", stateColour(st));
        ImGui::Dummy(ImVec2(tw, ImGui::GetTextLineHeight() + 4));
    }
    if (act && !s.lastBurst.empty()) { sameLineIf(ImGui::CalcTextSize(s.lastBurst.c_str()).x, 10 * gUi); ImGui::TextDisabled("%s", s.lastBurst.c_str()); }
    if (act && *s.keyNote) ImGui::TextColored(pal::warnAmber(), "%s", keyNoteText(s.keyNote));   // an encrypted call: why it is not decrypted
    if (act && s.inCall) {
        // the identities and the length come from the call being logged for this slot
        const DmrCall* cur = nullptr;
        for (const auto& c : t.callLog) if (c.active && c.slot == idx + 1) cur = &c;
        DmrCall c = cur ? *cur : DmrCall();
        if (!cur) { c.kind = s.callKind; c.src = s.src; c.dst = s.dst; c.idsKnown = s.src || s.dst; c.voiceFrames = s.voiceFrames; c.active = true; }
        ImGui::PushFont(a.mono, 0);
        ImGui::Text("%s", idText(c.src, c.idsKnown).c_str());
        ImGui::SameLine(0, 6 * gUi); ImGui::TextDisabled("->"); ImGui::SameLine(0, 6 * gUi);
        ImGui::Text("%s", targetText(c).c_str());
        ImGui::PopFont();
        sameLineIf(ImGui::CalcTextSize(kindName(c.kind)).x, 10 * gUi);
        ImGui::TextColored(pal::okGreen(), "%s", kindName(c.kind));
        char b[96];
        if (c.kind <= 2) snprintf(b, sizeof b, "%.1f s   %d voice frames   %d FEC errors", duration(c), c.voiceFrames, c.fecErrors);
        else snprintf(b, sizeof b, "%.1f s   %d FEC errors", std::max(0.0, c.endSec - c.startSec), c.fecErrors);
        ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr(b)); ImGui::PopTextWrapPos();
        std::string extra = flagsText(c);
        if (extra == "-") extra.clear();
        if (!c.alias.empty()) extra += (extra.empty() ? "" : "   ") + std::string("alias ") + c.alias;
        if (!extra.empty()) { ImGui::PushTextWrapPos(0); ImGui::TextColored(c.emergency ? pal::badRed() : kDim, "%s", extra.c_str()); ImGui::PopTextWrapPos(); }
    } else {
        { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(!on ? "start the receiver" : act ? "no call" : "nothing received on this slot"); ImGui::PopTextWrapPos(); }
    }
    if (act && s.bursts) {
        const ImVec4 col = s.rmsErr < 0.15f ? pal::okGreen() : s.rmsErr < 0.22f ? pal::warnAmber() : pal::badRed();
        ImGui::TextDisabled(tr("symbol error")); ImGui::SameLine(0, 5 * gUi);
        ImGui::TextColored(col, "%.2f", s.rmsErr);
        flowNext(12 * gUi); ImGui::TextDisabled("BER"); ImGui::SameLine(0, 5 * gUi); ImGui::Text("%.2f %%", s.ber * 100.f);
        flowNext(12 * gUi); ImGui::TextDisabled(tr("bursts")); ImGui::SameLine(0, 5 * gUi); ImGui::Text("%llu", (unsigned long long)s.bursts);
        flowEnd();
    }
    ImGui::EndChild();
}

// the frequency of a call that carries none (#892)
double callMhz(const App& a, const DmrCall& c) { return c.carrierId > 0 ? radioCenterMhz(a) + c.carrierHz / 1e6 : a.freqMhz; }

dect2::dmrcsv::Names csvNames(const DmrCall& c) {
    dect2::dmrcsv::Names n;
    if (c.idsKnown && c.src) n.source = idText(c.src, true);
    if (c.idsKnown && c.dst) n.target = targetText(c);
    return n;
}

// ---- the continuous CSV file and the length of the call list
struct CsvLog {
    bool loaded = false, on = false;
    dect2::dmrcsv::File file;
    std::string note;
};
CsvLog& csvLog() {
    static CsvLog s;
    if (!s.loaded) {
        s.loaded = true;
        s.on = plat::prefs().getB("dmr.csvOn", false);
        s.file.setBase(plat::prefs().getS("dmr.csvPath", plat::dataDir() + "/messages/dmr_calls.csv"));
        dect2::dmrCallLimit() = std::clamp(std::atoi(plat::prefs().getS("dmr.callKeep", "100").c_str()), 100, 2000);
    }
    return s;
}

void csvControls() {
    CsvLog& s = csvLog();
    if (ImGui::Checkbox(tr("Write each call to CSV"), &s.on)) {
        plat::prefs().setB("dmr.csvOn", s.on); plat::prefs().flush();
        if (s.on) s.note.clear();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Add every finished call to %s (a new file each day: name-YYYY-MM-DD).\nber_percent: bits repaired out of the protected bits of the call (vocoder, embedded signalling, slot type, data blocks)."), s.file.base().c_str());
    sameLineIf(ImGui::CalcTextSize(tr("File...")).x + 12 * gUi, -1.f);
    if (ImGui::SmallButton(tr("File..."))) {
        const std::string p = saveFileDialog("dmr_calls.csv");
        if (!p.empty()) { s.file.setBase(p); plat::prefs().setS("dmr.csvPath", p); plat::prefs().flush(); s.note.clear(); }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", s.file.base().c_str());
    flowNext(12 * gUi); ImGui::TextDisabled(tr("Keep calls")); ImGui::SameLine(0, 5 * gUi);
    ImGui::SetNextItemWidth(80 * gUi);
    const int keep = dect2::dmrCallLimit().load();
    if (ImGui::BeginCombo("##dmrkeep", std::to_string(keep).c_str())) {
        for (int n : {100, 500, 1000, 2000})
            if (ImGui::Selectable(std::to_string(n).c_str(), n == keep)) {
                dect2::dmrCallLimit() = n;
                plat::prefs().setS("dmr.callKeep", std::to_string(n)); plat::prefs().flush();
            }
        ImGui::EndCombo();
    }
    flowEnd();
    if (!s.note.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", s.note.c_str()); }
}

void callTable(App& a, float h) {
    const DmrTelemetry& t = a.rx.dmr;
    const bool on = live(a);
    static int filter = 0;   // #389: which kinds of call the table lists (not saved)
    {
        ImGui::AlignTextToFramePadding(); ImGui::TextDisabled(tr("Show")); ImGui::SameLine();
        ImGui::SetNextItemWidth(150 * gUi);
        if (ImGui::BeginCombo("##dmrcallfilter", dmrfilter::name(filter))) {
            for (int i = 0; i < 5; i++) if (ImGui::Selectable(dmrfilter::name(i), i == filter)) filter = i;
            ImGui::EndCombo();
        }
        h = std::max(40.f * gUi, h - ImGui::GetFrameHeightWithSpacing());
    }
    {
        static std::string note;
        static resexp::Table x;
        static uint64_t builtSeq = 0;
        static int builtFilter = -1;
        if (!on) { x.rows.clear(); builtFilter = -1; }
        else if (a.rx.seq != builtSeq || filter != builtFilter) {   // a long list is not rebuilt on every frame
            builtSeq = a.rx.seq; builtFilter = filter;
            x = resexp::Table();
            x.cols = dect2::dmrcsv::columns();
            for (const DmrCall* pc : sortedCalls(t)) {
                const DmrCall& c = *pc;
                if (c.active || !dmrfilter::shown(filter, c.kind)) continue;
                x.add(dect2::dmrcsv::row(c, callMhz(a, c), dect2::timefmt::zone(), dect2::timefmt::label(), csvNames(c)), c.unixSec);
            }
        }
        ImGui::SameLine();
        kit::exportBar(x, "dmr_calls", note, "dmrxc");
        h = std::max(40.f * gUi, h - ImGui::GetFrameHeightWithSpacing());
        csvControls();
        h = std::max(40.f * gUi, h - ImGui::GetFrameHeightWithSpacing());
    }
    // scrolls sideways when the panel is narrower than the columns, instead of squeezing them to dots
    if (!ImGui::BeginTable("##dmrcalls", 10 + (wideActive(a) ? 2 : 0), ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingFixedFit, ImVec2(0, h))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    if (wideActive(a)) { ImGui::TableSetupColumn(tr("Carrier"), ImGuiTableColumnFlags_WidthFixed, 66 * gUi); ImGui::TableSetupColumn(tr("Name"), ImGuiTableColumnFlags_WidthFixed, 110 * gUi); }   // #837
    ImGui::TableSetupColumn(tr("Time"), ImGuiTableColumnFlags_WidthFixed, 48 * gUi);
    ImGui::TableSetupColumn(tr("Slot"), ImGuiTableColumnFlags_WidthFixed, 34 * gUi);
    ImGui::TableSetupColumn(tr("Type"), ImGuiTableColumnFlags_WidthFixed, 96 * gUi);
    ImGui::TableSetupColumn(tr("Source"), ImGuiTableColumnFlags_WidthFixed, 74 * gUi);
    ImGui::TableSetupColumn(tr("Target"), ImGuiTableColumnFlags_WidthFixed, 74 * gUi);
    ImGui::TableSetupColumn(tr("Dur s"), ImGuiTableColumnFlags_WidthFixed, 48 * gUi);
    ImGui::TableSetupColumn(tr("Voice fr"), ImGuiTableColumnFlags_WidthFixed, 58 * gUi);
    ImGui::TableSetupColumn(tr("FEC err"), ImGuiTableColumnFlags_WidthFixed, 52 * gUi);
    ImGui::TableSetupColumn(tr("Alias / note"), ImGuiTableColumnFlags_WidthFixed, 160 * gUi);
    ImGui::TableSetupColumn(tr("Flags"), ImGuiTableColumnFlags_WidthFixed, 110 * gUi);
    tablew::headersRow();
    if (on) {
        for (const DmrCall* pc : sortedCalls(t)) {
            const DmrCall& c = *pc;
            if (!dmrfilter::shown(filter, c.kind)) continue;
            ImGui::TableNextRow();
            if (c.active) ImGui::PushStyleColor(ImGuiCol_Text, pal::okGreen());
            else if (c.emergency) ImGui::PushStyleColor(ImGuiCol_Text, pal::badRed());
            if (wideActive(a)) { ImGui::TableNextColumn(); wideCarrierCell(a, c.carrierId, c.carrierHz); ImGui::TableNextColumn(); wideNameCell(a, c.carrierId, c.carrierHz); }
            ImGui::TableNextColumn(); ImGui::TextUnformatted(clockText(c.startSec).c_str());
            ImGui::TableNextColumn(); if (c.slot) ImGui::Text("%d", c.slot); else ImGui::TextUnformatted("-");
            ImGui::TableNextColumn(); ImGui::TextUnformatted(kindName(c.kind));
            ImGui::TableNextColumn(); ImGui::TextUnformatted(idText(c.src, c.idsKnown).c_str());
            ImGui::TableNextColumn(); ImGui::TextUnformatted(targetText(c).c_str());
            ImGui::TableNextColumn(); if (c.kind <= 2 || c.endSec > c.startSec) ImGui::Text("%.1f", duration(c)); else ImGui::TextUnformatted("-");
            ImGui::TableNextColumn(); if (c.kind <= 2) ImGui::Text("%d", c.voiceFrames); else ImGui::TextUnformatted("-");
            ImGui::TableNextColumn(); ImGui::Text("%d", c.fecErrors);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(ellipsize(!c.alias.empty() ? c.alias : !c.note.empty() ? c.note : "-", ImGui::GetContentRegionAvail().x).c_str());   // a narrow tab: cut short, whole in the slot card
            ImGui::TableNextColumn(); ImGui::TextUnformatted(ellipsize(flagsText(c), ImGui::GetContentRegionAvail().x).c_str());
            if (c.active || c.emergency) ImGui::PopStyleColor();
        }
    }
    ImGui::EndTable();
}

void messageTable(App& a, float h) {
    const DmrTelemetry& t = a.rx.dmr;
    const bool on = live(a);
    {
        static std::string note;
        resexp::Table x; x.cols = {"time_s", "slot", "from", "to", "format", "crc_ok", "text"};
        if (on) for (size_t i = t.messages.size(); i-- > 0;) {
            const DmrMessage& m = t.messages[i];
            x.add({resexp::num(m.sec, 1), m.slot ? std::to_string(m.slot) : "", idText(m.src, true), (m.group ? "TG " : "") + withFleet(m.dst, m.group), m.format, m.crcOk ? "1" : "0", m.text});
        }
        kit::exportBar(x, "dmr_msgs", note, "dmrxm");
        h = std::max(40.f * gUi, h - ImGui::GetFrameHeightWithSpacing());
    }
    if (!ImGui::BeginTable("##dmrmsg", 7 + (wideActive(a) ? 2 : 0), ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingFixedFit, ImVec2(0, h))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    if (wideActive(a)) { ImGui::TableSetupColumn(tr("Carrier"), ImGuiTableColumnFlags_WidthFixed, 66 * gUi); ImGui::TableSetupColumn(tr("Name"), ImGuiTableColumnFlags_WidthFixed, 110 * gUi); }   // #837
    ImGui::TableSetupColumn(tr("Time"), ImGuiTableColumnFlags_WidthFixed, 48 * gUi);
    ImGui::TableSetupColumn(tr("Slot"), ImGuiTableColumnFlags_WidthFixed, 34 * gUi);
    ImGui::TableSetupColumn(tr("From"), ImGuiTableColumnFlags_WidthFixed, 74 * gUi);
    ImGui::TableSetupColumn(tr("To"), ImGuiTableColumnFlags_WidthFixed, 74 * gUi);
    ImGui::TableSetupColumn(tr("Format"), ImGuiTableColumnFlags_WidthFixed, 180 * gUi);
    ImGui::TableSetupColumn("CRC", ImGuiTableColumnFlags_WidthFixed, 36 * gUi);
    ImGui::TableSetupColumn(tr("Text"), ImGuiTableColumnFlags_WidthFixed, 260 * gUi);
    tablew::headersRow();
    if (on) {
        for (size_t i = t.messages.size(); i-- > 0;) {
            const DmrMessage& m = t.messages[i];
            ImGui::TableNextRow();
            if (wideActive(a)) { ImGui::TableNextColumn(); wideCarrierCell(a, m.carrierId, m.carrierHz); ImGui::TableNextColumn(); wideNameCell(a, m.carrierId, m.carrierHz); }
            ImGui::TableNextColumn(); ImGui::TextUnformatted(clockText(m.sec).c_str());
            ImGui::TableNextColumn(); if (m.slot) ImGui::Text("%d", m.slot); else ImGui::TextUnformatted("-");
            ImGui::TableNextColumn(); ImGui::TextUnformatted(idText(m.src, true).c_str());
            ImGui::TableNextColumn(); { char b[64]; snprintf(b, sizeof b, m.group ? "TG %s" : "%s", withFleet(m.dst, m.group).c_str()); ImGui::TextUnformatted(tr(b)); }
            ImGui::TableNextColumn(); ImGui::TextUnformatted(m.format.c_str());
            ImGui::TableNextColumn(); if (m.crcOk) ImGui::TextColored(pal::okGreen(), tr("ok")); else ImGui::TextColored(pal::badRed(), tr("bad"));
            ImGui::TableNextColumn(); ImGui::TextUnformatted(m.text.c_str());
        }
    }
    ImGui::EndTable();
}

// Talkgroup activity (4.0): airtime per talkgroup over the last 10 minutes, a 5-minute-bucket timeline and the busiest talkgroup right now.
void tgActivity(const DmrTelemetry& t) {
    static dect2::TgActivity act; static dect2::TgFollower fol; static double built = -1, nowS = 0; static size_t seenLog = 0;
    if (t.callLog.size() < seenLog) { act = dect2::TgActivity(); built = -1; }   // the log was cleared or the receiver restarted
    seenLog = t.callLog.size();
    const double wall = ImGui::GetTime();
    if (built < 0 || wall - built > 2.0) {
        built = wall; act = dect2::TgActivity(); nowS = 0;
        for (const auto& c : t.callLog) {
            if (c.kind != 0 && c.kind != 2) continue;   // group voice and all calls
            const double e = c.active ? std::max(c.endSec, c.startSec) : c.endSec;
            nowS = std::max(nowS, e);
            act.add(c.dst, c.src, c.startSec, e);
        }
    }
    const auto rows = act.ranking(nowS, 600);
    if (rows.empty()) { ImGui::TextDisabled("%s", tr("No group calls yet")); return; }
    const uint32_t busiest = fol.pick(act, nowS);
    ImGui::Text(tr("%s: TG %u"), tr("Busiest now"), busiest);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The talkgroup with the most airtime in the last 2 minutes. It only changes when another one is clearly busier for a while."));
    if (ImGui::BeginTable("##dmrtg", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
        ImGui::TableSetupColumn(tr("Talkgroup")); ImGui::TableSetupColumn(tr("Calls")); ImGui::TableSetupColumn(tr("Airtime s")); ImGui::TableSetupColumn(tr("Radios")); ImGui::TableSetupColumn(tr("Last 50 min"), ImGuiTableColumnFlags_WidthStretch);
        tablew::headersRow();
        for (size_t i = 0; i < rows.size() && i < 8; i++) {
            const auto& r = rows[i];
            ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::Text("%u", r.tg);
            ImGui::TableNextColumn(); ImGui::Text("%d", r.calls);
            ImGui::TableNextColumn(); ImGui::Text("%.0f", r.airtimeS);
            ImGui::TableNextColumn(); ImGui::Text("%d", r.radios);
            ImGui::TableNextColumn();
            const auto tl = act.timeline(r.tg, nowS, 300, 10);
            std::vector<float> f(tl.begin(), tl.end());
            ImGui::PushID((int)i);
            ImGui::PlotHistogram("##tl", f.data(), (int)f.size(), 0, nullptr, 0.f, 300.f, ImVec2(ImGui::GetContentRegionAvail().x, 18 * gUi));
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
}

// #892: every talkgroup heard, on which frequency and slot, kept beyond the 100-call log until Clear; CSV for analysis elsewhere
void tgFreqTable(App& a) {
    const auto rows = S.tgFreq.rows();
    ImGui::TextDisabled(tr("%zu talkgroup / frequency / slot rows since the start"), rows.size());
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Save CSV...##dmrtgf"))) {
        const std::string p = saveFileDialog("dmr-talkgroups.csv");
        if (!p.empty()) {
            dect2::SaveStream o(std::filesystem::path(reinterpret_cast<const char8_t*>(p.c_str())), std::ios::binary);
            o << S.tgFreq.csv();
            S.tgFreqNote = o ? tr("saved") : tr("could not write the file");
        }
    }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Clear##dmrtgf"))) { S.tgFreq.clear(); S.tgFreqNote.clear(); }
    if (!S.tgFreqNote.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", S.tgFreqNote.c_str()); }
    if (rows.empty()) return;
    const float h = std::min(220.f * gUi, ImGui::GetTextLineHeightWithSpacing() * (float)(rows.size() + 2));
    if (!ImGui::BeginTable("##dmrtgf", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit, ImVec2(0, h))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Talkgroup")); ImGui::TableSetupColumn(tr("MHz")); ImGui::TableSetupColumn(tr("Slot")); ImGui::TableSetupColumn(tr("Calls"));
    ImGui::TableSetupColumn(tr("Airtime s")); ImGui::TableSetupColumn(tr("Radios")); ImGui::TableSetupColumn(tr("Last heard"), ImGuiTableColumnFlags_WidthStretch);
    tablew::headersRow();
    const int64_t now = (int64_t)time(nullptr);
    for (const auto* r : rows) {
        ImGui::TableNextRow(); ImGui::TableNextColumn();
        if (r->privateCall) ImGui::Text("%u (%s)", r->tg, tr("private")); else ImGui::Text("%u", r->tg);
        ImGui::TableNextColumn(); if (r->freqHz > 0) ImGui::Text("%.5f", r->freqHz / 1e6); else ImGui::TextDisabled("-");
        ImGui::TableNextColumn(); if (r->slot) ImGui::Text("%d", r->slot); else ImGui::TextDisabled("-");
        ImGui::TableNextColumn(); ImGui::Text("%d", r->calls);
        ImGui::TableNextColumn(); ImGui::Text("%.0f", r->airtimeSec);
        ImGui::TableNextColumn(); ImGui::Text("%zu", r->radios.size());
        ImGui::TableNextColumn(); ImGui::Text(tr("%llds ago"), (long long)std::max<int64_t>(0, now - r->lastWall));
    }
    ImGui::EndTable();
}

void callsView(App& a) {
    const DmrTelemetry& t = a.rx.dmr;
    const bool on = live(a);
    const float W = ImGui::GetContentRegionAvail().x;
    const float gap = 8 * gUi;
    const float cw = (W - gap) * 0.5f;
    // room for the rows a narrow card wraps to (the counters go to a second line), so nothing ends cut at the bottom
    const float cardH = ImGui::GetTextLineHeightWithSpacing() * (cw < 300 * gUi ? 6.f : 5.f) + ImGui::GetFrameHeight() + 14 * gUi;
    {   // the voice monitor's strip, the same in every voice mode
        voiceui::Link l;
        l.live = on; l.locked = on && t.state == 2; l.codecName = "AMBE+2"; l.codecId = "ambe2";
        l.codecReady = dect2::codec::pluginLoaded("ambe2") || dect2::dmrAmbeAvailable(nullptr);
        l.errorRate = on && t.dataValid ? t.ber : -1.f;
        voiceui::strip(a, "dmr", "DMR", l);
    }
    slotCard(a, 0, cw, cardH);
    ImGui::SameLine(0, gap);
    slotCard(a, 1, cw, cardH);
    // what the vocoder situation is, where a person looks for the sound
    ImGui::Spacing();
    codecHelpButton(CodecHelp::DmrAmbe);
    ImGui::SameLine();
    {
        std::string vp;
        const bool plug = dect2::codec::pluginLoaded("ambe2", &vp);
        const bool mbe = plug || dect2::dmrAmbeAvailable(&vp);
        if (mbe) helpHint(tr("Voice codec loaded"), plug ? tr("AMBE+2 plug-in. Encrypted calls are shown as ENC and decoded only with your own key.") : tr("AMBE+2 through the mbelib you installed. Encrypted calls are decoded only with your own key."));
        // missing: the codec banner at the top of the panel and the AMBE+2 chip already say it
        if (mbe) ImGui::TextDisabled("%s", tr(vp.c_str()));
        voiceKeysLink(a);   // encrypted DMR is detected and skipped (docs/KEYS.md); the Keys window explains what is supported
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(tr("Listen to"));
        ImGui::SameLine();
        ImGui::SetNextItemWidth(130 * gUi);
        const char* ls[3] = {"first heard", "slot 1", "slot 2"};
        loadSlot();
        if (ImGui::BeginCombo("##dmrlisten", ls[S.listenSlot])) {
            for (int i = 0; i < 3; i++) if (ImGui::Selectable(ls[i], S.listenSlot == i)) { S.listenSlot = i; plat::prefs().setI("dmrListenSlot", i); plat::prefs().flush(); }
            ImGui::EndCombo();
        }
        if (t.audioSlot && on) { ImGui::SameLine(); ImGui::TextDisabled(tr("playing slot %d"), t.audioSlot); }
        if (ImGui::TreeNode(trw("Install helper"))) { appcodec::codecInstallHelper("ambe2"); ImGui::TreePop(); }
    }
    if (on && !t.cachInfo.empty() && t.cachInfo != "null") ImGui::TextDisabled("CACH: %s", t.cachInfo.c_str());
    if (on && t.trunk.type && ImGui::TreeNode(trw("Trunked system"))) {   // type detected from the control blocks: no setting
        ImGui::TextUnformatted(dect2::dmrTrunkSummary(t.trunk).c_str());
        for (const auto& a : t.trunk.adjacent) ImGui::TextDisabled("%s %d: %s %d", tr("Adjacent site"), a.site, tr("rest channel"), a.rest);
        for (const auto& a : t.trunk.active) ImGui::Text(tr("LSN %2d: %s %d"), a.lsn, tr("group"), a.tg);
        for (const auto& g : t.trunk.grants) if (t.trunk.active.empty()) ImGui::Text("%d > %d  %s %d", g.src, g.tg, tr("channel"), g.channel);
        ImGui::TreePop();
    }
    if (on && t.xpt.seen && ImGui::TreeNode(trw("Hytera XPT"))) {   // recognised from its control blocks: no setting
        ImGui::TextUnformatted(dect2::xptSummary(t.xpt).c_str());
        helpHint(tr("Field positions"), tr("Inferred from the control blocks. The maker publishes no description."));
        for (int i = 0; i < 24; i++) {
            const auto& l = t.xpt.lsn[i];
            if (l.status < 0) continue;
            ImGui::Text(tr("LSN %2d: %s %d"), i + 1, l.status == 3 ? "group" : l.status == 2 ? "private" : l.status == 0 ? "idle" : "?", l.tg);
        }
        for (const auto& c : t.xpt.calls) ImGui::Text("%u > %u  LCN %d", c.source, c.target, c.lcn);
        for (const auto& a : t.xpt.adjacent) ImGui::TextDisabled("%s %d: %s %d", tr("Adjacent site"), a.site, tr("free LCN"), a.freeLcn);
        ImGui::TreePop();
    }
    ImGui::Spacing();
    const float rest = ImGui::GetContentRegionAvail().y;
    const float lh = ImGui::GetTextLineHeightWithSpacing();
    const float msgH = std::max(70.f * gUi, std::min(rest * 0.34f, 150.f * gUi));
    if (on && ImGui::TreeNode(trw("Talkgroup activity"))) { tgActivity(t); ImGui::TreePop(); }
    if (ImGui::TreeNode(trw("Talkgroups by frequency and slot"))) { tgFreqTable(a); ImGui::TreePop(); }
    ImGui::TextDisabled(tr("Call log (%zu)"), on ? t.callLog.size() : (size_t)0);
    callTable(a, std::max(60.f * gUi, rest - msgH - 2 * lh - 8 * gUi));
    { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(tr("Text messages (%zu)"), on ? t.messages.size() : (size_t)0); ImGui::PopTextWrapPos(); }
    messageTable(a, std::max(40.f * gUi, ImGui::GetContentRegionAvail().y));
}

// under a watched entry: the last GPS position (LRRP) of the radio, or of any radio that sent to the talkgroup, and a button for the map
void watchPosition(App& a, const dect2::voice::WatchEntry& e) {
    if (!e.mode.empty() && e.mode != "dmr") return;
    const dect2::voice::IdList ids(e.match);
    const DmrLocation* best = nullptr;
    for (const auto& l : a.rx.dmr.locations)
        if (l.hasFix && (ids.matchId(l.src) || ids.matchId(l.dst)) && (!best || l.unixSec >= best->unixSec)) best = &l;
    if (!best) { ImGui::TextDisabled("%s", tr("No GPS position heard yet (needs LRRP data)")); return; }
    const double age = std::max(0.0, (double)std::time(nullptr) - best->unixSec);
    ImGui::Text(tr("%s %.5f, %.5f  (radio %u, %s)"), tr("Last position"), best->lat, best->lon, best->src, age < 90 ? tr("just now") : (std::to_string((int)(age / 60)) + " " + tr("min ago")).c_str());
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Show on map##wlmap"))) { dmrMapFocus(best->src, best->lat, best->lon); S.view = 1; }
}

void tab(App& a) {
    kit::modeHeader({9, "DMR", live(a) ? 1 : a.engine.running() ? 2 : 0, -1000.f, a.freqMhz * 1e6});
    kit::modeNav("dmrv", S.view, {{tr("Live"), 0}, {tr("Calls"), 3}, {tr("Map"), 1}, {tr("Table"), 2, true}, {tr("Watch"), 90, true}});
    if (S.view != 0) voiceui::silenceLine(a, "dmr", live(a), dect2::codec::pluginLoaded("ambe2") || dect2::dmrAmbeAvailable(nullptr));   // the Live view's strip has it already
    if (S.view == 90) { watchui::watchView(a, "dmr", [&a](const dect2::voice::WatchEntry& e) { watchPosition(a, e); }); return; }
    if (S.view == 3) { kit::sessionItems(9, 1, "dmr"); return; }
    if (S.view == 1) { dmrMap(a); return; }
    if (S.view == 2) { dmrTable(a); return; }
    if (ImGui::Checkbox(tr("Fleet numbers"), &fleetIds())) { plat::prefs().setB("dmr.fleetIds", fleetIds()); plat::prefs().flush(); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Show radio IDs and talkgroups also as Tier III fleet numbers (prefix-fleet-number, as some\nprogramming software shows them: 328-20-223). The exported tables carry them too."));
    callsView(a);
}

// ---------------------------------------------------------------- the list on the right

void list(App& a) {
    if (!live(a)) { { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(a.engine.running() ? "starting" : "start the receiver to see calls"); ImGui::PopTextWrapPos(); } return; }
    if (resultsClearButton("dmr")) a.engine.clearResults(11);   // also the whole-span receivers
    const DmrTelemetry& t = a.rx.dmr;
    { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(tr("%llu calls and messages"), (unsigned long long)t.calls); ImGui::PopTextWrapPos(); }
    if (!ImGui::BeginTable("##dmrlist", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit, ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("S", ImGuiTableColumnFlags_WidthFixed, 18 * gUi);
    ImGui::TableSetupColumn(tr("From"), ImGuiTableColumnFlags_WidthStretch, 1.f);
    ImGui::TableSetupColumn(tr("To"), ImGuiTableColumnFlags_WidthStretch, 1.f);
    ImGui::TableSetupColumn("s", ImGuiTableColumnFlags_WidthFixed, 38 * gUi);
    tablew::headersRow();
    for (const DmrCall* pc : sortedCalls(t)) {
        const DmrCall& c = *pc;
        ImGui::TableNextRow();
        if (c.active) ImGui::PushStyleColor(ImGuiCol_Text, pal::okGreen());
        else if (c.emergency) ImGui::PushStyleColor(ImGuiCol_Text, pal::badRed());
        else if (c.kind >= 3) ImGui::PushStyleColor(ImGuiCol_Text, kDim);
        ImGui::TableNextColumn(); if (c.slot) ImGui::Text("%d", c.slot); else ImGui::TextUnformatted("-");
        ImGui::TableNextColumn(); ImGui::TextUnformatted(c.kind == 4 ? "control" : idText(c.src, c.idsKnown).c_str());
        ImGui::TableNextColumn(); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(c.kind == 4 ? (c.note.empty() ? "-" : c.note.c_str()) : targetText(c).c_str()); ImGui::PopTextWrapPos();   // a stretched column: wraps
        ImGui::TableNextColumn(); if (c.kind <= 2) ImGui::Text("%.1f", duration(c)); else ImGui::TextUnformatted("-");
        if (c.active || c.emergency || c.kind >= 3) ImGui::PopStyleColor();
    }
    ImGui::EndTable();
}

// ---------------------------------------------------------------- the plots under the tabs

void levelLines(const char* name) {
    static const double lv[4] = {-3, -1, 1, 3}, th[3] = {-2, 0, 2};
    plt::Spec sp; sp.LineColor = ImVec4(0.5f, 0.55f, 0.6f, 0.55f); sp.LineWeight = 1.f;
    for (int i = 0; i < 4; i++) {
        const double xs[2] = {-1e6, 1e6}, ys[2] = {lv[i], lv[i]};
        plt::PlotLine(i == 0 ? name : "level", xs, ys, 2, sp);
    }
    (void)th;
}

void historyLine(const char* id, const char* ylabel, const std::deque<float>& h, ImVec2 size, double yMin, double yMax) {
    if (plt::BeginPlot(id, size, plt::Flags_NoLegend | plt::Flags_NoTitle)) {
        plt::SetupAxes("reports (~4/s)", ylabel, 0, 0);
        plt::SetupAxisLimits(plt::X1, 0, 240, plt::Cond_Always);
        plt::SetupAxisLimits(plt::Y1, yMin, yMax, plt::Cond_Always);
        if (!h.empty()) {
            std::vector<float> v(h.begin(), h.end());
            plt::Spec sp; sp.LineColor = pal::accent(); sp.LineWeight = 1.2f;
            plt::PlotLine("h", v.data(), (int)v.size(), sp);
        }
        plt::EndPlot();
    }
}

void panels(App& a) {
    const DmrTelemetry& t = a.rx.dmr;
    const bool on = live(a);
    const float W = ImGui::GetContentRegionAvail().x, H = ImGui::GetContentRegionAvail().y;
    const float gap = 12 * gUi, colW = std::max(120.f, (W - 5 * gap) / 4.f);
    const float plotH = std::max(70.f, H - ImGui::GetTextLineHeightWithSpacing() - 8);
    const ImVec2 sz(colW, plotH);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + gap);

    ImGui::BeginGroup();
    captionFit(colW, "4FSK symbols (last %zu)", on ? t.eye.size() : (size_t)0);   // the captions are never wider than their plots
    if (plt::BeginPlot("##dmrsym", sz, plt::Flags_NoLegend | plt::Flags_NoTitle)) {
        plt::SetupAxes(nullptr, nullptr, plt::AxisFlags_NoTickLabels, 0);
        plt::SetupAxisLimits(plt::X1, 0, 800, plt::Cond_Always);
        plt::SetupAxisLimits(plt::Y1, -4.5, 4.5, plt::Cond_Always);
        const double ticks[4] = {-3, -1, 1, 3};
        const char* labels[4] = {"-3", "-1", "+1", "+3"};
        plt::SetupAxisTicks(plt::Y1, ticks, 4, labels);
        levelLines("levels");
        if (on && !t.eye.empty()) {
            plt::Spec sp; sp.Marker = plt::Marker_Circle; sp.MarkerSize = 1.6f;
            const ImVec4 c = pal::accent(0.60f);
            sp.MarkerFillColor = c; sp.MarkerLineColor = c; sp.LineColor = c;
            plt::PlotScatter("symbols", t.eye.data(), (int)t.eye.size(), 1.0, 0.0, sp);
        }
        plt::EndPlot();
    }
    ImGui::EndGroup();

    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW, "Level histogram");
    if (plt::BeginPlot("##dmrhist", sz, plt::Flags_NoLegend | plt::Flags_NoTitle)) {
        plt::SetupAxes(nullptr, nullptr, 0, plt::AxisFlags_NoTickLabels | plt::AxisFlags_AutoFit);
        plt::SetupAxisLimits(plt::X1, -5, 5, plt::Cond_Always);
        float mx = 1;
        std::vector<double> x(40), y(40);
        for (int i = 0; i < 40; i++) {
            x[(size_t)i] = -5.0 + 0.25 * i + 0.125;
            y[(size_t)i] = on ? t.levelHist[i] : 0;
            mx = std::max<float>(mx, (float)y[(size_t)i]);
        }
        plt::SetupAxisLimits(plt::Y1, 0, mx * 1.1, plt::Cond_Always);
        plt::Spec sp; sp.LineColor = pal::accent(0.85f); sp.FillColor = pal::accent(0.75f);
        plt::PlotBars("bins", x.data(), y.data(), 40, 0.22, sp);
        static const double lv[4] = {-3, -1, 1, 3};
        plt::Spec ms; ms.LineColor = ImVec4(0.9f, 0.9f, 0.9f, 0.40f); ms.Flags = plt::InfLines_Vertical;
        plt::PlotInfLines("levels", lv, 4, ms);
        plt::EndPlot();
    }
    ImGui::EndGroup();

    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW, "SNR of the symbols (dB)");
    historyLine("##dmrsnr", "dB", S.snr, sz, 0, 40);
    ImGui::EndGroup();

    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW, "Bit error rate (%%)");
    double top = 1.0;
    for (float v : S.ber) top = std::max<double>(top, v);
    historyLine("##dmrber", "%", S.ber, sz, 0, top * 1.1);
    ImGui::EndGroup();
}

// ---------------------------------------------------------------- the Receiver tab

void spectrumPlotDmr(const DmrTelemetry& t, bool on, ImVec2 sz) {
    if (plt::BeginPlot("##dmrspec", sz, plt::Flags_NoLegend | plt::Flags_NoTitle)) {
        plt::SetupAxes("kHz", "dB", 0, 0);
        plt::SetupAxisLimits(plt::X1, -12, 12, plt::Cond_Always);
        plt::SetupAxisLimits(plt::Y1, -70, 3, plt::Cond_Always);
        if (const ModeTuning* mt = modeTuning(11)) {   // the 12.5 kHz channel, as on the main spectrum
            const double h = mt->bandwidthMhz * 1e3 / 2, edges[2] = {-h, h};
            plt::Spec band; band.FillColor = pal::accent(0.14f);
            plt::PlotVBand("band", -h, h, band);
            plt::Spec es; es.LineColor = pal::accent(0.40f); es.LineWeight = 1.f;
            plt::PlotInfLines("bandedges", edges, 2, es);
        }
        if (on && !t.spectrumDb.empty()) {
            const int n = (int)t.spectrumDb.size();
            std::vector<double> x((size_t)n), y((size_t)n);
            for (int i = 0; i < n; i++) { x[(size_t)i] = -12.0 + 24.0 * (i + 0.5) / n; y[(size_t)i] = t.spectrumDb[(size_t)i]; }
            plt::Spec sp; sp.LineColor = pal::accent(); sp.LineWeight = 1.2f;
            plt::PlotLine("spectrum", x.data(), y.data(), n, sp);
        }
        plt::EndPlot();
    }
}

void receiver(App& a) {
    easeui::repeaterPicker(a, "DMR");
    radioidui::section(dect2::RadioIdKind::Dmr);
    tgdirui::section(dect2::TgKind::Dmr);
    wideCarriersTable(a, 0);
    const DmrTelemetry& t = a.rx.dmr;
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    voiceWhyRow(a, dect2::dmrWhy(t));
    const float W = ImGui::GetContentRegionAvail().x, H = ImGui::GetContentRegionAvail().y;
    const float gap = 10 * gUi, cw = (W - 2 * gap) / 3.f;
    const bool stack = cw < 260 * gUi;   // a narrow tab: the three blocks one under the other (the tab scrolls)
    auto u = [](uint64_t v) { return (unsigned long long)v; };
    // one block of key/value lines in its own column
    auto block = [&](const char* id, auto&& rows, auto&& after) {
        ImGui::BeginChild(id, stack ? ImVec2(W, 0) : ImVec2(cw, H), stack ? ImGuiChildFlags_AutoResizeY : ImGuiChildFlags_None);
        if (ImGui::BeginTable("##kv", 2, ImGuiTableFlags_SizingFixedFit)) {
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 150 * gUi);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch, 1.f);
            rows();
            ImGui::EndTable();
        }
        after();
        ImGui::EndChild();
    };
    auto none = [] {};
    auto kv = [&](const char* k, const char* fmt, auto... v) {
        ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextDisabled("%s", tr(k));
        ImGui::TableNextColumn(); ImGui::PushFont(a.mono, 0); ImGui::Text(tr(fmt), v...); ImGui::PopFont();
    };
    auto head = [&](const char* s) { ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextColored(pal::heading(), "%s", s); ImGui::TableNextColumn(); };
    static const char* st[5] = {"-", "voice", "data", "idle", "control"};

    block("##dmr_a", [&] {
        head("Signal");
        kv("state", "%s", t.state == 2 ? "locked, decoding" : t.state == 1 ? "partly locked" : "searching");
        kv("link", "%s", t.link.empty() ? "-" : t.link.c_str());
        if (t.cc >= 0) kv("colour code", "%d", t.cc); else kv("colour code", "-");
        kv(N_("slots followed"), "%d", t.slotsLocked);
        kv("slot 1", "%s", t.slot[0].active ? st[t.slot[0].state % 5] : "-");
        kv("slot 2", "%s", t.slot[1].active ? st[t.slot[1].state % 5] : "-");
        kv("level", "%.1f dBFS", t.levelDbfs);
        if (t.noiseDbfs > -119) kv("noise floor", "%.1f dBFS", t.noiseDbfs); else kv("noise floor", "-");
        if (t.cnrDb > 0) kv("C/N 12.5 kHz", "%.1f dB", t.cnrDb); else kv("C/N 12.5 kHz", "-");
        kv(N_("symbol SNR"), "%.1f dB", t.snrDb);
        kv("carrier offset", "%+.0f Hz", t.cfoHz);
        kv("deviation", N_("%.0f Hz of 1944"), t.devHz);
        kv("symbol clock", "%+.1f ppm", t.symbolPpm);
        kv(N_("bit error rate"), "%.3f %%", t.ber * 100.f);
        if (!t.cachInfo.empty() && t.cachInfo != "null") { head("CACH"); ImGui::TextDisabled("%s", t.cachInfo.c_str()); }
    }, none);
    if (!stack) ImGui::SameLine(0, gap);
    block("##dmr_b", [&] {
        head("Frame syncs");
        for (int i = 0; i < 9; i++) if (t.syncCount[i] || i < 4) kv(dmr::syncName(i), "%llu", u(t.syncCount[i]));
        head("Bursts");
        kv("voice", "%llu", u(t.voiceBursts));
        kv(N_("  with embedded LC"), "%llu", u(t.embeddedBursts));
        kv(N_("reverse channel"), "%llu", u(t.rcBursts));
        kv("idle", "%llu", u(t.idleOk));
        kv("unknown", "%llu", u(t.unknownBursts));
        for (int i = 0; i < 12; i++) if (t.burstCount[i]) kv(dmr::dataTypeName(i), "%llu", u(t.burstCount[i]));
        head("Symbol decisions");
        kv(N_("level -3"), "%llu", u(t.levelCount[0])); kv(N_("level -1"), "%llu", u(t.levelCount[1]));
        kv(N_("level +1"), "%llu", u(t.levelCount[2])); kv(N_("level +3"), "%llu", u(t.levelCount[3]));
    }, none);
    if (!stack) ImGui::SameLine(0, gap);
    block("##dmr_c", [&] {
        head("FEC");
        const uint64_t tot = t.blocksOk + t.blocksBad;
        kv(N_("blocks ok / bad"), "%llu / %llu", u(t.blocksOk), u(t.blocksBad));
        kv(N_("block error rate"), "%.2f %%", tot ? 100.0 * (double)t.blocksBad / (double)tot : 0.0);
        kv(N_("BPTC clean"), "%llu", u(t.bptcOk));
        kv(N_("BPTC repaired"), "%llu", u(t.bptcFixed));
        kv(N_("BPTC lost"), "%llu", u(t.bptcFail));
        kv(N_("slot type repaired"), "%llu", u(t.golayFixed));
        kv(N_("slot type lost"), "%llu", u(t.golayFail));
        kv(N_("RS(12,9) clean"), "%llu", u(t.rsOk));
        kv(N_("RS(12,9) repaired"), "%llu", u(t.rsFixed));
        kv(N_("RS(12,9) lost"), "%llu", u(t.rsFail));
        kv(N_("CRC ok / bad"), "%llu / %llu", u(t.crcOk), u(t.crcBad));
        kv(N_("trellis ok / lost"), "%llu / %llu", u(t.trellisOk), u(t.trellisFail));
        kv(N_("EMB ok / lost"), "%llu / %llu", u(t.embOk), u(t.embFail));
        kv(N_("emb. LC ok / lost"), "%llu / %llu", u(t.embLcOk), u(t.embLcFail));
        kv(N_("calls, messages"), "%llu", u(t.calls));
    }, [&] {
        ImGui::Spacing();
        ImGui::TextColored(pal::heading(), tr("Channel spectrum"));
        spectrumPlotDmr(t, true, ImVec2(std::max(100.f, ImGui::GetContentRegionAvail().x), std::min(170.f * gUi, std::max(90.f * gUi, ImGui::GetContentRegionAvail().y))));
    });
}

// ---------------------------------------------------------------- status bar, top bar, meters

void status(App& a) {
    const bool run = a.engine.running(), on = live(a);
    const DmrTelemetry& t = a.rx.dmr;
    StatusPanel panel;   // a tinted panel behind the status lines (they wrap in a narrow window)
    statusIqLamp(a);
    lamp("Sync", !on ? 0 : t.state == 2 ? 1 : t.state == 1 ? 2 : 0); flowNext(12 * gUi);
    lamp("Colour code", !on ? 0 : t.cc >= 0 ? 1 : 0); flowNext(12 * gUi);
    lamp("Slot 1", !on ? 0 : t.slot[0].active ? 1 : 0); flowNext(12 * gUi);
    lamp("Slot 2", !on ? 0 : t.slot[1].active ? 1 : 0); flowNext(10 * gUi);
    ImGui::TextDisabled("|"); flowNext(10 * gUi);
    auto ro = [&](const char* label, const std::string& val) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", tr(label)); ImGui::SameLine(0, 5 * gUi);
        ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(tr(val.c_str())); ImGui::PopFont();
        flowNext(15 * gUi);
    };
    char b[64];
    if (!on) { ro("State", run ? "starting" : "stopped"); return; }
    ro("Link", t.link.empty() ? "-" : t.link);
    if (t.cc >= 0) { snprintf(b, sizeof b, "%d", t.cc); ro("CC", b); }
    snprintf(b, sizeof b, "%+.0f Hz", t.cfoHz); ro("CFO", b);
    snprintf(b, sizeof b, "%.1f dB", t.snrDb); ro("SNR", b);
    snprintf(b, sizeof b, "%llu", (unsigned long long)t.calls); ro("Calls", b);
    snprintf(b, sizeof b, "%llu / %llu", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad); ro("FEC ok/bad", b);
}

void summary(const App& a, std::string& l1, std::string& l2) {
    const DmrTelemetry& t = a.rx.dmr;
    l1 = "DMR";
    if (!live(a)) return;
    static const char* st[5] = {"-", "voice", "data", "idle", "ctrl"};
    char b[128];
    if (t.state == 0) snprintf(b, sizeof b, "searching");
    else snprintf(b, sizeof b, "%s  CC %d  S1 %s  S2 %s  SNR %.0f dB", t.link.empty() ? "locked" : t.link.c_str(), t.cc,
                  t.slot[0].active ? st[t.slot[0].state % 5] : "-", t.slot[1].active ? st[t.slot[1].state % 5] : "-", t.snrDb);
    l2 = b;
}

void synth(App& a, bool& changed) {
    SynthConfig& sc = a.tune.synth;
    ImGui::TextDisabled(tr("colour code"));
    ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(60 * gUi);
    int cc = sc.modeOpt[0] == 0 ? 1 : sc.modeOpt[0] < 0 ? 0 : sc.modeOpt[0];
    if (ImGui::SliderInt("##dcc", &cc, 0, 15)) { sc.modeOpt[0] = cc == 1 ? 0 : cc == 0 ? -1 : cc; changed = true; }
    flowNext(10 * gUi); ImGui::TextDisabled(tr("talkgroups"));
    ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(60 * gUi);
    int tg = sc.modeOpt[1] == 0 ? 3 : sc.modeOpt[1];
    if (ImGui::SliderInt("##dtg", &tg, 1, 8)) { sc.modeOpt[1] = tg == 3 ? 0 : tg; changed = true; }
    flowNext(10 * gUi); ImGui::TextDisabled(tr("link"));
    ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(130 * gUi);
    static const char* links[3] = {"base station", "direct mode", "mobile"};
    const int lk = std::max(0, std::min(2, (int)sc.modeOpt[2]));
    if (ImGui::BeginCombo("##dlink", links[lk])) {
        for (int i = 0; i < 3; i++) if (ImGui::Selectable(links[i], lk == i)) { sc.modeOpt[2] = i; changed = true; }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Base station: both time slots, continuous.\nDirect mode: one handset, bursts of single calls.\nMobile: a handset talking to a repeater (the uplink)."));
    flowNext(10 * gUi); ImGui::TextDisabled(tr("traffic"));
    ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(80 * gUi);
    static const char* traffic[3] = {"normal", "quiet", "busy"};
    const int tr = std::max(0, std::min(2, (int)sc.modeOpt[3]));
    if (ImGui::BeginCombo("##dtr", traffic[tr])) {
        for (int i = 0; i < 3; i++) if (ImGui::Selectable(traffic[i], tr == i)) { sc.modeOpt[3] = i; changed = true; }
        ImGui::EndCombo();
    }
    flowNext(10 * gUi); ImGui::TextDisabled("SNR");
    ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(80 * gUi);
    float snr = (float)sc.snrDb;
    if (ImGui::SliderFloat("##dsnr", &snr, 5, 45, "%.0f dB")) { sc.snrDb = snr; changed = true; }
    flowNext(10 * gUi); ImGui::TextDisabled("CFO");
    ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(100 * gUi);
    float cfo = (float)(sc.cfoHz / 1e3);
    if (ImGui::SliderFloat("##dcfo", &cfo, -5, 5, "%.2f kHz")) { sc.cfoHz = cfo * 1e3; changed = true; }
}

void meters(const App& a, std::vector<ModeMeter>& out) {
    const DmrTelemetry& t = a.rx.dmr;
    out.push_back({"SNR  dB", "%.1f", t.snrDb, 0, 40, t.state == 0 ? 0 : t.snrDb >= 15 ? 1 : t.snrDb >= 8 ? 2 : 3});
    out.push_back({"LEVEL  dBFS", "%.1f", t.levelDbfs, -100, 0, 0});
    out.push_back({"DEVIATION  Hz", "%.0f", t.devHz, 0, 3000, t.state == 0 ? 0 : (t.devHz > 1500 && t.devHz < 2400) ? 1 : 2});
    out.push_back({"BER  %", "%.2f", t.ber * 100.0, 0, 10, t.state == 0 ? 0 : t.ber < 0.01f ? 1 : t.ber < 0.05f ? 2 : 3});
}

} // namespace

void dmrCsvPump(App& a) {
    CsvLog& s = csvLog();   // also loads the length of the call list
    const auto calls = dect2::dmrcsv::queue().take();
    if (!s.on) return;
    for (const DmrCall& c : calls) {
        std::string err;
        if (s.file.append(c, callMhz(a, c), dect2::timefmt::zone(), dect2::timefmt::label(), csvNames(c), err)) continue;
        s.note = err; s.on = false;
        plat::prefs().setB("dmr.csvOn", false); plat::prefs().flush();
        break;
    }
}

extern const ModeUi kDmrUi;
const ModeUi kDmrUi = {
    .sideTitle = "CALLS",
    .tabName = "Calls",
    .tabIcon = Ic::Radio,
    .tab = tab,
    .receiver = receiver,
    .stream = false,
    .list = list,
    .panels = panels,
    .status = status,
    .summary = summary,
    .synth = synth,
    .tick = tick,
    .meters = meters,
};
