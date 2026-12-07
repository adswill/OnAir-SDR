// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISM sensors screens: the device table (sortable, with a history sparkline per device), the live log, the unknown signals with a pulse
// viewer for reporting them, band presets and the privacy note.
#include "dect2/common/time_fmt.h"
#include "app.h"
#include "../d40/d40_ui.h"
#include "ook_scatter_ui.h"
#include "ease/ease_ui.h"
#include "dect2/ism/ism_rx.h"
#include "dect2/ism/ism_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>

namespace {

struct State {
    int view = 0;                // 0 devices, 1 log, 2 unknown signals, 3 supported devices
    int kind = 0;                // filter: 0 all, then kKinds
    int sel = -1;                // the selected unknown signal (index in raws, newest first)
    double selSec = -1;          // its time, so the selection stays on it as new ones arrive
    bool wasRunning = false;
    OokScatterState scatter;
};
State S;

const char* const kKinds[] = {"All", "Weather", "TPMS", "Remote", "Energy", "Meter", "Sensor", "Z-Wave"};
const char* const* kindLabels() {
    static const char* const labels[] = {tr("All"), tr("Weather"), tr("TPMS"), tr("Remote"), tr("Energy"), tr("Meter"), tr("Sensor"), tr("Z-Wave")};
    return labels;
}
const char* kindLabel(const std::string& kind) {
    for (size_t i = 0; i < IM_ARRAYSIZE(kKinds); ++i) if (kind == kKinds[i]) return kindLabels()[i];
    return tr("Unknown");
}

bool live(const App& a) { return a.rx.standard == 29; }   // the engine reports its standard code minus one

std::string hhmmss(int64_t t) {
    return dect2::timefmt::clock(t);
}

std::string ago(int64_t t) {
    if (t <= 0) return "-";
    const long d = (long)(std::time(nullptr) - t);
    if (d < 60) return std::to_string(std::max(0L, d)) + " " + tr("seconds");
    if (d < 3600) return std::to_string(d / 60) + " " + tr("minutes");
    return std::to_string(d / 3600) + " " + tr("hours");
}

std::string fixed0(double v) { char b[32]; snprintf(b, sizeof b, "%.0f", v); return b; }
std::string fixed1(double v) { char b[32]; snprintf(b, sizeof b, "%.1f", v); return b; }
std::string fixed3(double v) { char b[32]; snprintf(b, sizeof b, "%.3f", v); return b; }

std::string freqText(const dect2::IsmTelemetry& t, double hz) {
    char b[32];
    if (t.centerHz > 0) snprintf(b, sizeof b, "%.3f MHz", hz / 1e6);
    else snprintf(b, sizeof b, "%+.1f kHz", hz / 1e3);   // a file: from the dial
    return b;
}

void presets(App& a) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", tr("Band"));
    struct P { const char* name; double mhz; const char* tip; };
    static const P ps[] = {{"315", 315.0, N_("315 MHz: tyre pressure sensors (Toyota PMV-107J, Schrader and others), garage door and gate remotes, alarm sensors (USA, Canada, Japan)")},
                           {"345", 345.0, N_("345 MHz: Honeywell and Vivint door, window and motion sensors (USA)")},
                           {"390", 390.0, N_("390 MHz: garage door and gate remotes (USA)")},
                           {"433.92", 433.92, N_("433.92 MHz: weather stations, thermometers, remotes, doorbells, TPMS (Europe, Asia)")},
                           {"868.3", 868.3, N_("868.3 MHz: Bresser, LaCrosse IT+, Fine Offset / Ecowitt (Europe); 868.95 MHz wireless M-Bus fits in the same band")},
                           {"868.95", 868.95, N_("868.95 MHz: wireless M-Bus T and C mode water, heat and gas meters")},
                           {"915", 915.0, N_("915 MHz: weather stations and sensors in the Americas and Australia")}};
    for (const auto& p : ps) {
        flowNext(6 * gUi);
        const bool on = std::fabs(a.freqMhz - p.mhz) < 0.0005;
        if (on) ImGui::PushStyleColor(ImGuiCol_Button, pal::accent(0.45f));
        if (ImGui::SmallButton(p.name)) tuneFreq(a, p.mhz);
        if (on) ImGui::PopStyleColor();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(p.tip));
    }
    flowNext(6 * gUi);
    ImGui::SetNextItemWidth(120 * gUi);
    if (ImGui::BeginCombo("##ismzw", tr("Z-Wave"))) {
        struct Z { const char* name; double mhz; };
        static const Z zs[] = {{N_("Europe 868.40 (R1 / R2)"), 868.40}, {N_("Europe 868.42 (R2)"), 868.42}, {N_("Europe 869.85 (R1 / R2)"), 869.85},
                               {N_("USA / Canada 908.40 (R1 / R2)"), 908.40}, {N_("USA / Canada 908.42 (R2)"), 908.42}, {N_("USA / Canada 916.00 (R3)"), 916.00},
                               {N_("Australia / NZ 921.40 (R1 / R2)"), 921.40}, {N_("Australia / NZ 919.80 (R2)"), 919.80}, {N_("Hong Kong 919.80"), 919.80},
                               {N_("Israel 916.00"), 916.00}, {N_("India 865.20"), 865.20}, {N_("Russia 869.00"), 869.00}, {N_("Japan 922.50"), 922.50},
                               {N_("Korea 920.90"), 920.90}, {N_("China 868.40"), 868.40}};
        for (const auto& z : zs) if (ImGui::Selectable(tr(z.name))) tuneFreq(a, z.mhz);
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Tune to a Z-Wave channel (ITU-T G.9959): R1 9.6 kbit/s, R2 40 kbit/s, R3 100 kbit/s. Passive receive only."));
    flowNext(6 * gUi);
    ImGui::SetNextItemWidth(100 * gUi);
    if (ImGui::BeginCombo("##ismsfx", tr("Sigfox"))) {
        static const struct { const char* n; double mhz; } sx[] = {{N_("RC1 Europe 868.130"), 868.130}, {N_("RC2 USA 902.200"), 902.200}, {N_("RC3 / RC4 920.800"), 920.800}};
        for (const auto& z : sx) if (ImGui::Selectable(tr(z.n))) { tuneFreq(a, z.mhz); S.view = 5; }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Tune to a Sigfox uplink band: 192 kHz around the dial. Passive receive only."));
    flowNext(6 * gUi);
    ImGui::SetNextItemWidth(110 * gUi);
    ImGui::Combo("##ismkind", &S.kind, kindLabels(), IM_ARRAYSIZE(kKinds));
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Show only one kind of device."));
    ImGui::SameLine(0, 10 * gUi);
    if (ImGui::SmallButton(tr("Clear"))) a.engine.ism().clearDevices();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Forget the devices, the log and the unknown signals."));
}

void privacyNote() {
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Privacy: these are other people's devices. Only what they broadcast openly is shown (model, the ID it sends, its "
                        "readings); nothing is looked up, combined or sent anywhere, and meter and Z-Wave S0 / S2 data is not decrypted. Tyre sensor IDs can "
                        "follow a car: do not record or share them."));
    ImGui::PopTextWrapPos();
}

bool kindShown(const std::string& k) { return S.kind == 0 || k == kKinds[S.kind]; }

void sparkline(const dect2::IsmDevice& d, float w, float h) {
    if (d.hist.size() < 2) { ImGui::Dummy(ImVec2(w, h)); return; }
    float lo = *std::min_element(d.hist.begin(), d.hist.end()), hi = *std::max_element(d.hist.begin(), d.hist.end());
    if (hi - lo < 1e-3f) { lo -= 0.5f; hi += 0.5f; }
    ImGui::PushStyleColor(ImGuiCol_PlotLines, pal::accent());
    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0, 0, 0, 0));
    ImGui::PlotLines("##sp", d.hist.data(), (int)d.hist.size(), 0, nullptr, lo, hi, ImVec2(w, h));
    ImGui::PopStyleColor(2);
    if (ImGui::IsItemHovered()) {
        const std::string tip = d.histName + ": " + std::to_string(d.hist.size()) + " " + tr("readings") + ", " + fixed1(lo) + " " + tr("to") + " " + fixed1(hi) + " " + d.histUnit;
        ImGui::SetTooltip("%s", tip.c_str());
    }
}

void deviceView(App& a) {
    const dect2::IsmTelemetry& t = a.rx.ism;
    std::vector<const dect2::IsmDevice*> v;
    for (const auto& d : t.devices) if (kindShown(d.kind)) v.push_back(&d);
    const ImGuiTableFlags fl = ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit |
                               ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Sortable | ImGuiTableFlags_Resizable;
    if (!ImGui::BeginTable("##ismdev", 10, fl, ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupScrollFreeze(1, 1);
    ImGui::TableSetupColumn(tr("Model"), ImGuiTableColumnFlags_DefaultSort | ImGuiTableColumnFlags_WidthFixed, 165 * gUi);
    ImGui::TableSetupColumn(tr("ID"));
    ImGui::TableSetupColumn(tr("Ch"));
    ImGui::TableSetupColumn(tr("Batt"));
    ImGui::TableSetupColumn(tr("Readings"), ImGuiTableColumnFlags_NoSort, 300 * gUi);
    ImGui::TableSetupColumn(tr("History"), ImGuiTableColumnFlags_NoSort, 90 * gUi);
    ImGui::TableSetupColumn(tr("RSSI"));
    ImGui::TableSetupColumn(tr("Last seen"), ImGuiTableColumnFlags_PreferSortDescending);
    ImGui::TableSetupColumn(tr("Count"), ImGuiTableColumnFlags_PreferSortDescending);
    ImGui::TableSetupColumn(tr("Frequency"));
    ImGui::TableHeadersRow();
    if (ImGuiTableSortSpecs* ss = ImGui::TableGetSortSpecs()) {
        if (ss->SpecsCount > 0) {
            const int col = ss->Specs[0].ColumnIndex;
            const bool asc = ss->Specs[0].SortDirection == ImGuiSortDirection_Ascending;
            std::stable_sort(v.begin(), v.end(), [&](const dect2::IsmDevice* x, const dect2::IsmDevice* y) {
                int c = 0;
                switch (col) {
                case 0: c = x->model.compare(y->model); break;
                case 1: c = x->id.compare(y->id); break;
                case 2: c = (x->channel - y->channel) + (x->channelName.compare(y->channelName)); break;
                case 3: c = x->battery - y->battery; break;
                case 6: c = x->rssiDb < y->rssiDb ? -1 : x->rssiDb > y->rssiDb; break;
                case 7: c = x->lastSec < y->lastSec ? -1 : x->lastSec > y->lastSec; break;
                case 8: c = x->count < y->count ? -1 : x->count > y->count; break;
                case 9: c = x->freqHz < y->freqHz ? -1 : x->freqHz > y->freqHz; break;
                default: break;
                }
                return asc ? c < 0 : c > 0;
            });
        }
    }
    for (size_t i = 0; i < v.size(); i++) {
        const dect2::IsmDevice& d = *v[i];
        ImGui::PushID((int)i);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(d.model.c_str());
        if (ImGui::IsItemHovered()) {
            const std::string tip = std::string(kindLabel(d.kind)) + ", " + (d.fsk ? "FSK" : "OOK") + ", " + tr("checked by") + " " + d.mic;
            ImGui::SetTooltip("%s", tip.c_str());
        }
        ImGui::TableNextColumn(); ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(d.id.c_str()); ImGui::PopFont();
        ImGui::TableNextColumn();
        if (!d.channelName.empty()) ImGui::TextUnformatted(d.channelName.c_str());
        else if (d.channel >= 0) ImGui::Text("%d", d.channel);
        else ImGui::TextDisabled("-");
        ImGui::TableNextColumn();
        if (d.battery == 1) ImGui::TextColored(pal::okGreen(), "%s", tr("ok"));
        else if (d.battery == 0) ImGui::TextColored(pal::warnAmber(), "%s", tr("low"));
        else ImGui::TextDisabled("-");
        ImGui::TableNextColumn();
        const std::string r = dect2::ismReadingText(d.fields);
        ImGui::TextUnformatted(r.c_str());
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", r.c_str());
        ImGui::TableNextColumn();
        sparkline(d, 86 * gUi, ImGui::GetTextLineHeight());
        ImGui::TableNextColumn(); ImGui::Text("%.0f dB", d.rssiDb);
        if (ImGui::IsItemHovered()) {
            const std::string tip = std::string(tr("burst power")) + " " + fixed1(d.rssiDb) + " dBFS, " + fixed1(d.snrDb) + " dB " + tr("over the noise");
            ImGui::SetTooltip("%s", tip.c_str());
        }
        ImGui::TableNextColumn(); ImGui::TextUnformatted(ago(d.lastWall).c_str());
        if (ImGui::IsItemHovered()) {
            const std::string tip = std::string(tr("last")) + " " + hhmmss(d.lastWall) + ", " + tr("first") + " " + hhmmss(d.firstWall);
            ImGui::SetTooltip("%s", tip.c_str());
        }
        ImGui::TableNextColumn(); ImGui::Text("%llu", (unsigned long long)d.count);
        ImGui::TableNextColumn(); ImGui::TextUnformatted(freqText(t, d.freqHz).c_str());
        ImGui::PopID();
    }
    ImGui::EndTable();
}

// Z-Wave: the devices grouped by Home ID (the first 8 hex digits of the ID), one row per node, with its last command. S0 / S2
// traffic shows only that it is encrypted.
void zwaveView(App& a) {
    const dect2::IsmTelemetry& t = a.rx.ism;
    std::vector<const dect2::IsmDevice*> v;
    for (const auto& d : t.devices) if (d.kind == "Z-Wave" && d.id.size() > 9) v.push_back(&d);
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Z-Wave (ITU-T G.9959) frames, grouped by Home ID. Passive receive only: S0 and S2 traffic stays encrypted and is never decrypted."));
    ImGui::PopTextWrapPos();
    if (v.empty()) { ImGui::TextDisabled("%s", tr("no Z-Wave frames yet: tune to a Z-Wave channel with the Z-Wave menu")); return; }
    std::stable_sort(v.begin(), v.end(), [](const dect2::IsmDevice* x, const dect2::IsmDevice* y) {
        const int c = x->id.compare(0, 8, y->id, 0, 8);
        return c != 0 ? c < 0 : atoi(x->id.c_str() + 9) < atoi(y->id.c_str() + 9);
    });
    if (!ImGui::BeginTable("##ismzwt", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV,
                           ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Node")); ImGui::TableSetupColumn(tr("PHY")); ImGui::TableSetupColumn(tr("Last seen")); ImGui::TableSetupColumn(tr("RSSI"));
    ImGui::TableSetupColumn(tr("Frames")); ImGui::TableSetupColumn(tr("Last command"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();
    std::string home;
    for (size_t i = 0; i < v.size(); i++) {
        const dect2::IsmDevice& d = *v[i];
        if (d.id.compare(0, 8, home) != 0) {
            home = d.id.substr(0, 8);
            size_t nodes = 0;
            for (const auto* o : v) nodes += o->id.compare(0, 8, home) == 0;
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted((std::string(tr("Home ID")) + " " + home).c_str()); ImGui::PopFont();
            ImGui::TableNextColumn(); ImGui::TextUnformatted((std::to_string(nodes) + " " + tr("nodes")).c_str());
        }
        ImGui::PushID((int)i);
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::PushFont(a.mono, 0); ImGui::Text("%s %s", tr("Node"), d.id.c_str() + 9); ImGui::PopFont();
        ImGui::TableNextColumn(); ImGui::TextUnformatted(d.model.c_str() + 7);
        if (ImGui::IsItemHovered()) {
            const std::string tip = std::string(tr("checked by")) + " " + d.mic;
            ImGui::SetTooltip("%s", tip.c_str());
        }
        ImGui::TableNextColumn(); ImGui::TextUnformatted(ago(d.lastWall).c_str());
        if (ImGui::IsItemHovered()) {
            const std::string tip = std::string(tr("last")) + " " + hhmmss(d.lastWall) + ", " + tr("first") + " " + hhmmss(d.firstWall);
            ImGui::SetTooltip("%s", tip.c_str());
        }
        ImGui::TableNextColumn(); ImGui::Text("%.0f dB", d.rssiDb);
        ImGui::TableNextColumn(); ImGui::Text("%llu", (unsigned long long)d.count);
        ImGui::TableNextColumn();
        std::string cmd;   // everything from the command class on: class, command and values
        bool after = false;
        for (const auto& f : d.fields) {
            if (f.name == "Command Class") after = true;
            if (!after) continue;
            if (!cmd.empty()) cmd += ", ";
            cmd += dect2::ismReadingText({f});
        }
        if (cmd.empty()) cmd = tr("no payload (acknowledgement or empty frame)");
        ImGui::TextUnformatted(cmd.c_str());
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", dect2::ismReadingText(d.fields).c_str());
        ImGui::PopID();
    }
    ImGui::EndTable();
}

// Sigfox: uplinks merged over their repetitions, and the 192 kHz waterfall of the UNB bursts.
void sigfoxView(App& a) {
    const dect2::IsmTelemetry& t = a.rx.ism;
    const dect2::SigfoxTelemetry& sf = t.sigfox;
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Sigfox uplinks (ultra-narrowband DBPSK, 100 or 600 bit/s) within 192 kHz of the dial; the Sigfox mode shows more. Passive receive only: payloads are "
                        "often encrypted by the application; the CRC is checked, the authentication code is shown as received, never checked (the key is secret)."));
    ImGui::PopTextWrapPos();
    if (!sf.active) { ImGui::TextDisabled("%s", tr("the dial is not on a Sigfox band: use the Sigfox menu (868.130 / 902.200 / 920.800 MHz)")); return; }
    const float h = 110 * gUi, w = ImGui::GetContentRegionAvail().x;
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(8, 12, 20, 255));
    if (sf.cols > 0) {
        const size_t nr = sf.rows.size() / (size_t)sf.cols;
        const float cw = w / (float)sf.cols, rh = h / (float)dect2::kSigfoxRowsMax;
        for (size_t r = 0; r < nr; r++)
            for (int c = 0; c < sf.cols; c++) {
                const int v = sf.rows[r * (size_t)sf.cols + (size_t)c];
                if (v < 40) continue;
                const float y = p0.y + h - (float)(nr - r) * rh;
                dl->AddRectFilled(ImVec2(p0.x + c * cw, y), ImVec2(p0.x + (c + 1) * cw + 0.5f, y + rh + 0.5f), IM_COL32(40 + v * 3 / 4, 80 + v / 2, 255 - v / 2, 255));
            }
    }
    ImGui::Dummy(ImVec2(w, h));
    ImGui::TextDisabled("-96 kHz"); ImGui::SameLine(w / 2 - 20 * gUi); ImGui::TextDisabled("%s", tr("dial")); ImGui::SameLine(w - 50 * gUi); ImGui::TextDisabled("+96 kHz");
    if (sf.messages.empty()) { ImGui::TextDisabled("%s", tr("no Sigfox messages yet")); return; }
    if (!ImGui::BeginTable("##ismsfx", 8, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV,
                           ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Time")); ImGui::TableSetupColumn(tr("Device ID")); ImGui::TableSetupColumn(tr("Seq")); ImGui::TableSetupColumn(tr("Payload"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn(tr("Frequency")); ImGui::TableSetupColumn(tr("Level")); ImGui::TableSetupColumn(tr("Reps")); ImGui::TableSetupColumn(tr("MAC / CRC"));
    ImGui::TableHeadersRow();
    for (const auto& m : sf.messages) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::TextUnformatted(hhmmss(m.wallTime).c_str());
        ImGui::PushFont(a.mono, 0);
        ImGui::TableNextColumn(); ImGui::TextUnformatted(m.id.c_str());
        ImGui::TableNextColumn(); ImGui::Text("%u", m.seq);
        ImGui::TableNextColumn(); ImGui::TextUnformatted(m.payload.empty() ? tr("(empty)") : m.payload.c_str());
        ImGui::PopFont();
        ImGui::TableNextColumn(); ImGui::TextUnformatted(freqText(t, m.freqs.empty() ? 0 : m.freqs[0]).c_str());
        ImGui::TableNextColumn(); ImGui::Text("%.0f dB", m.levelDb);
        ImGui::TableNextColumn(); ImGui::Text("%d", m.reps);
        ImGui::TableNextColumn(); ImGui::TextDisabled("%s / %s", m.mac.c_str(), m.crc.c_str());
    }
    ImGui::EndTable();
}

void logView(App& a) {
    const dect2::IsmTelemetry& t = a.rx.ism;
    if (ImGui::SmallButton(tr("Copy"))) {
        std::string txt;
        for (const auto& e : t.events) {
            char b[512];
            snprintf(b, sizeof b, "%s\t%s\t%s\t%s\t%s\t%.0f dB\n", hhmmss(e.wallTime).c_str(), e.unknown ? tr("unknown") : e.model.c_str(), e.id.c_str(),
                     freqText(t, e.freqHz).c_str(), e.text.c_str(), e.rssiDb);
            txt += b;
        }
        ImGui::SetClipboardText(txt.c_str());
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Copy the log, one packet per line."));
    if (!ImGui::BeginTable("##ismlog", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV,
                           ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Time")); ImGui::TableSetupColumn(tr("Device")); ImGui::TableSetupColumn(tr("ID")); ImGui::TableSetupColumn(tr("Frequency"));
    ImGui::TableSetupColumn(tr("Reading"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();
    for (const auto& e : t.events) {
        if (!e.unknown) {
            bool shown = S.kind == 0;
            for (const auto& d : t.devices) if (d.model == e.model && d.id == e.id) { shown = kindShown(d.kind); break; }
            if (!shown) continue;
        } else if (S.kind != 0) continue;
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::TextUnformatted(hhmmss(e.wallTime).c_str());
        ImGui::TableNextColumn();
        if (e.unknown) ImGui::TextColored(pal::warnAmber(), "%s", tr("unknown")); else ImGui::TextUnformatted(e.model.c_str());
        ImGui::TableNextColumn(); ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(e.id.empty() ? "-" : e.id.c_str()); ImGui::PopFont();
        ImGui::TableNextColumn(); ImGui::TextUnformatted(freqText(t, e.freqHz).c_str());
        ImGui::TableNextColumn(); ImGui::TextUnformatted(e.text.c_str());
    }
    ImGui::EndTable();
    if (t.events.empty()) ImGui::TextDisabled("%s", tr("nothing heard yet"));
}

// the pulses of the selected unknown signal: a trace, its timings and a line to copy for a report
void pulseViewer(App& a, const dect2::IsmRaw& r) {
    const dect2::IsmTelemetry& t = a.rx.ism;
    const std::string heading = hhmmss(r.wallTime) + ", " + (r.fsk ? "FSK" : "OOK") + " " + r.guess.code + ", " +
                                std::to_string(r.pulses.size()) + " " + tr("pulses") + ", " + tr("at") + " " +
                                freqText(t, r.freqHz) + ", " + fixed0(r.snrDb) + " dB " + tr("over the noise");
    ImGui::TextUnformatted(heading.c_str());
    if (r.guess.shortUs > 0) {
        ImGui::SameLine();
        const std::string timing = std::string(tr("short")) + " " + fixed0(r.guess.shortUs) + " us, " + tr("long") + " " + fixed0(r.guess.longUs) + " us";
        ImGui::TextDisabled("%s", timing.c_str());
    }
    if (r.fsk) {
        ImGui::SameLine();
        const std::string deviation = std::string(tr("deviation")) + " ±" + fixed0(r.fskDevHz / 1e3) + " kHz";
        ImGui::TextDisabled("%s", deviation.c_str());
    }
    if (ImGui::SmallButton(tr("Copy pulses"))) {
        std::string s;
        char b[64];
        snprintf(b, sizeof b, "%s %s %.0f us/%.0f us;", r.fsk ? "FSK" : "OOK", r.guess.code.c_str(), r.guess.shortUs, r.guess.longUs);
        s += b;
        for (const auto& p : r.pulses) { snprintf(b, sizeof b, " %.0f/%.0f", p.pulseUs, p.gapUs); s += b; }
        ImGui::SetClipboardText(s.c_str());
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Copy the line code and every pulse / gap in microseconds, to report the device."));
    // the trace: the first 60 ms or so, scaled to the width
    const float W = ImGui::GetContentRegionAvail().x, H = 60 * gUi;
    const ImVec2 o = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(o, ImVec2(o.x + W, o.y + H), IM_COL32(0, 0, 0, 40));
    double total = 0;
    for (const auto& p : r.pulses) total += p.pulseUs + std::min(p.gapUs, 20000.f);
    const double span = std::max(1000.0, std::min(total, 60000.0)), sx = (W - 4) / span;
    double x = 0;
    const float yh = o.y + 8 * gUi, yl = o.y + H - 8 * gUi;
    const ImU32 c = ImGui::GetColorU32(pal::accent());
    for (const auto& p : r.pulses) {
        if (x > span) break;
        const float x0 = o.x + 2 + (float)(x * sx), x1 = o.x + 2 + (float)(std::min(span, x + p.pulseUs) * sx);
        x += p.pulseUs;
        const float x2 = o.x + 2 + (float)(std::min(span, x + std::min(p.gapUs, 20000.f)) * sx);
        x += std::min(p.gapUs, 20000.f);
        dl->AddLine(ImVec2(x0, yl), ImVec2(x0, yh), c);
        dl->AddLine(ImVec2(x0, yh), ImVec2(x1, yh), c);
        dl->AddLine(ImVec2(x1, yh), ImVec2(x1, yl), c);
        dl->AddLine(ImVec2(x1, yl), ImVec2(x2, yl), c);
    }
    ImGui::Dummy(ImVec2(W, H));
    const std::string shown = std::string(tr("shown")) + " " + fixed1(span / 1000) + " ms / " + fixed1(total / 1000) + " ms";
    ImGui::TextDisabled("%s", shown.c_str());
    d40IsmClassifyLine(r);   // 4.0: line code classifier (app/d40)
    {
        std::vector<dect2::ookscatter::Burst> bs;
        bs.reserve(a.rx.ism.raws.size());
        int cur = -1;
        for (size_t i = a.rx.ism.raws.size(); i-- > 0;) {
            if (a.rx.ism.raws[i].fsk) continue;
            dect2::ookscatter::Burst b;
            for (const auto& p : a.rx.ism.raws[i].pulses) b.push_back({p.pulseUs, p.gapUs});
            if (&a.rx.ism.raws[i] == &r) cur = (int)bs.size();
            bs.push_back(std::move(b));
        }
        ookScatterPanel(bs, cur, S.scatter);
    }
    // the timings
    if (ImGui::BeginChild("##isml", ImVec2(0, ImGui::GetContentRegionAvail().y), ImGuiChildFlags_Borders)) {
        ImGui::PushFont(a.mono, 0);
        std::string line;
        for (size_t i = 0; i < r.pulses.size(); i++) {
            char b[40];
            snprintf(b, sizeof b, "%6.0f/%-6.0f ", r.pulses[i].pulseUs, r.pulses[i].gapUs);
            line += b;
            if (i % 8 == 7) { ImGui::TextUnformatted(line.c_str()); line.clear(); }
        }
        if (!line.empty()) ImGui::TextUnformatted(line.c_str());
        ImGui::PopFont();
    }
    ImGui::EndChild();
}

void rawView(App& a) {
    const dect2::IsmTelemetry& t = a.rx.ism;
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Bursts no protocol accepted. The line code is a guess from the pulse and gap lengths (PWM, PPM, Manchester, NRZ); copy a signal's pulses to report a device that is not decoded yet."));
    ImGui::PopTextWrapPos();
    if (t.raws.empty()) { ImGui::TextDisabled("%s", tr("none yet")); return; }
    if (S.selSec >= 0) { S.sel = -1; for (size_t i = 0; i < t.raws.size(); i++) if (t.raws[i].sec == S.selSec) { S.sel = (int)i; break; } }
    const float lw = std::min(320 * gUi, ImGui::GetContentRegionAvail().x * 0.4f);
    if (ImGui::BeginChild("##ismraws", ImVec2(lw, ImGui::GetContentRegionAvail().y), ImGuiChildFlags_Borders)) {
        for (size_t i = 0; i < t.raws.size(); i++) {
            const auto& r = t.raws[i];
            char b[160];
            snprintf(b, sizeof b, "%s  %s %s  %zu p  %s##r%zu", hhmmss(r.wallTime).c_str(), r.fsk ? "FSK" : "OOK", r.guess.code.c_str(), r.pulses.size(),
                     freqText(t, r.freqHz).c_str(), i);
            if (ImGui::Selectable(b, S.sel == (int)i)) { S.sel = (int)i; S.selSec = r.sec; }
        }
    }
    ImGui::EndChild();
    ImGui::SameLine();
    if (ImGui::BeginChild("##ismpv", ImVec2(0, ImGui::GetContentRegionAvail().y))) {
        if (S.sel >= 0 && S.sel < (int)t.raws.size()) pulseViewer(a, t.raws[S.sel]);
        else ImGui::TextDisabled("%s", tr("select a signal on the left"));
    }
    ImGui::EndChild();
}

void supportedView() {
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("The formats follow rtl_433 (GPL-2.0); each decoder names the rtl_433 device file it was written from (Z-Wave: ITU-T G.9959, not from rtl_433). A reading is shown only when its CRC or checksum passes (or, for the few without one, when the frame repeats)."));
    ImGui::PopTextWrapPos();
    if (!ImGui::BeginTable("##ismsup", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV,
                           ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Device")); ImGui::TableSetupColumn(tr("Kind")); ImGui::TableSetupColumn(tr("Modulation")); ImGui::TableSetupColumn(tr("rtl_433 file"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();
    for (const auto& p : dect2::ismProtocols()) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::TextUnformatted(p.name);
        ImGui::TableNextColumn(); ImGui::TextUnformatted(p.kind);
        ImGui::TableNextColumn(); ImGui::TextUnformatted(p.fsk ? "FSK" : "OOK");
        ImGui::TableNextColumn(); ImGui::TextDisabled("src/devices/%s", p.file);
    }
    ImGui::EndTable();
}

// ---------------------------------------------------------------- hooks

void tick(App& a) {
    if (!a.engine.running()) { S.wasRunning = false; return; }
    S.wasRunning = true;
}

void tab(App& a) {
    if (easeui::autoBandControl(a, "ismAutoBand", a.rx.ism.blocksOk)) presets(a);
    privacyNote();
    subNav("ismv", S.view, {N_("Devices"), N_("Log"), N_("Unknown"), N_("Supported"), N_("Z-Wave"), N_("Sigfox")});
    if (S.view == 3) { supportedView(); return; }
    if (!live(a)) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr(a.engine.running() ? N_("starting") : N_("start the receiver to hear the devices around you"))); ImGui::PopTextWrapPos(); return; }
    if (S.view == 0) deviceView(a); else if (S.view == 1) logView(a); else if (S.view == 4) zwaveView(a); else if (S.view == 5) sigfoxView(a); else rawView(a);
}

void list(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", tr(a.engine.running() ? N_("starting") : N_("stopped"))); return; }
    const dect2::IsmTelemetry& t = a.rx.ism;
    if (!ImGui::BeginTable("##ismside", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit, ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupColumn(tr("Device")); ImGui::TableSetupColumn(tr("Seen"), ImGuiTableColumnFlags_WidthStretch);
    for (const auto& d : t.devices) {
        if (!kindShown(d.kind)) continue;
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::TextUnformatted(d.model.c_str());
        if (ImGui::IsItemHovered()) {
            const std::string tip = "ID " + d.id + ": " + dect2::ismReadingText(d.fields);
            ImGui::SetTooltip("%s", tip.c_str());
        }
        ImGui::TableNextColumn(); ImGui::TextDisabled("%s", ago(d.lastWall).c_str());
    }
    ImGui::EndTable();
    if (t.devices.empty()) ImGui::TextDisabled("%s", tr("none yet"));
}

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", tr(a.engine.running() ? N_("starting") : N_("stopped"))); return; }
    const dect2::IsmTelemetry& t = a.rx.ism;
    auto kv = [&](const char* k, const std::string& value) {
        ImGui::TextDisabled("%s", tr(k)); kvColumn(130 * gUi);
        ImGui::PushFont(a.mono, 0); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(value.c_str()); ImGui::PopTextWrapPos(); ImGui::PopFont();
    };
    std::string state;
    if (t.state == 0) {
        state = tr("waiting for samples");
    } else {
        state = std::to_string(t.devices.size()) + " " + tr("devices") + ", " +
                std::to_string(t.blocksOk) + " " + tr("packets");
        if (t.sigfox.active && t.sigfox.frames)
            state += ", " + std::to_string(t.sigfox.messages.size()) + " " + tr("Sigfox messages");
        else
            state += ", " + std::to_string(t.blocksBad) + " " + tr("unknown packets");
    }
    kv(N_("state"), state);
    kv(N_("bursts"), std::to_string(t.bursts) + " " + tr("bursts detected") + ", " + std::to_string(t.blocksOk) + " " + tr("decoded packets") + ", " + std::to_string(t.blocksBad) + " " + tr("unknown packets"));
    kv(N_("last packet"), fixed1(t.snrDb) + " dB " + tr("over the noise"));
    kv(N_("noise floor"), fixed1(t.noiseDb) + " dBFS " + tr("per bin"));
    if (t.centerHz > 0) kv(N_("band"), fixed3((t.centerHz - t.inputRate / 2) / 1e6) + " " + tr("to") + " " + fixed3((t.centerHz + t.inputRate / 2) / 1e6) + " MHz");
    kv(N_("input"), fixed3(t.inputRate / 1e6) + " Msps, " + fixed1(t.levelDb) + " dBFS");
    kv(N_("signal time"), fixed1(t.timeSec) + " s");
}

void status(App& a) {
    const bool run = a.engine.running(), on = live(a);
    const SignalStats& st = a.spec.stats;
    const AdcStatus adc = classifyAdc(st.rmsDbfs, st.peak, st.clipFraction);
    StatusPanel panel;
    lamp("IQ", run ? (adc == AdcStatus::Overload ? 3 : (adc == AdcStatus::Good ? 1 : 2)) : 0, (int)Ic::Wave); flowNext(12 * gUi);
    lamp(tr("Heard"), !on ? 0 : a.rx.ism.dataValid ? 1 : 0); flowNext(10 * gUi);
    ImGui::TextDisabled("|"); flowNext(10 * gUi);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", tr("State")); ImGui::SameLine(0, 5 * gUi);
    ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(!on ? (run ? tr("starting") : tr("stopped")) : dect2::ismSummary(a.rx.ism).c_str()); ImGui::PopFont();
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = tr("ISM sensors");
    if (live(a)) l2 = dect2::ismSummary(a.rx.ism);
}

} // namespace

extern const ModeUi kIsmUi;
const ModeUi kIsmUi = {
    .sideTitle = N_("DEVICES"),
    .tabName = N_("Sensors"),
    .tabIcon = Ic::Radio,
    .tab = tab,
    .receiver = receiver,
    .list = list,
    .status = status,
    .summary = summary,
    .tick = tick,
};
