// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RC and mesh link screens: the links heard (Reticulum destinations, ExpressLRS links, MAVLink systems, FrSky and FlySky transmitters), their frames, and a map of
// the MAVLink positions. Receive only. Encrypted or bound payload stays structure only; the ExpressLRS binding phrase or UID is typed here, kept in memory and never saved.
#include "app.h"
#include "ui/ui_common.h"
#include "i18n/i18n.h"
#include "../adsb/adsb_map.h"
#include "rc_chart.h"
#include "dect2/common/time_fmt.h"
#include "dect2/rclink/rc_rx.h"
#include "dect2/rclink/rc_binding.h"
#include "dect2/rclink/rc_tel.h"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <string>

namespace {

using rcui::chart;

struct State {
    int view = 0;
    char phrase[64] = {};
    bool invalidUid = false;
    int domain = 2;              // EU868
    int elrsRateHz = 0;
    int air = 0;
    adsbmap::View map;
    bool mapFit = true;
    dect2::TrendSeries volt, alt, link;   // the Trends view: MAVLink battery and altitude, link state (sampled while the tab is open)
    uint64_t voltN = 0, altN = 0;         // MAVLink messages already sampled
};
State S;

bool live(const App& a) { return a.rx.standard == 361; }   // the engine reports its standard code minus one

void banner(App& a) {
    const int mask = a.rx.rclink.protocols;
    ImGui::AlignTextToFramePadding();
    char cl[40]; snprintf(cl, sizeof cl, "%s##rc", tr("Clear"));
    if (ImGui::Button(cl)) a.engine.rclink().clearResults();
    flowNext(10 * gUi);
    if (mask & dect2::rclink::Elrs) {
        const auto& domains = dect2::rcElrsDomains();
        const bool inBand = a.freqMhz >= 2400 && a.freqMhz <= 2480;
        const auto ism = std::ranges::find_if(domains, &dect2::RcElrsDomain::is2G4);
        const int selected = inBand && !domains[S.domain].is2G4() ? (int)(ism - domains.begin()) : S.domain;
        ImGui::SetNextItemWidth(130 * gUi);
        if (ImGui::BeginCombo(tr("Domain"), domains[selected].name)) {
            for (int i = 0; i < (int)domains.size(); ++i) {
                if (ImGui::Selectable(domains[i].name, i == selected)) {
                    S.domain = i;
                    a.engine.rclink().setElrsDomain(i);
                    tuneFreq(a, domains[i].tuneHz() / 1e6);
                }
            }
            ImGui::EndCombo();
        }
        flowNext(10 * gUi);
        if (domains[selected].is2G4()) {
            constexpr int flrc = dect2::RcLinkReceiver::kFlrcOnly;
            auto rateLabel = [](int hz) -> std::string {
                if (hz == flrc) return "FLRC";
                return hz ? std::to_string(hz) + " Hz" : tr("Auto");
            };
            const std::string preview = rateLabel(S.elrsRateHz);
            ImGui::SetNextItemWidth(120 * gUi);
            if (ImGui::BeginCombo(tr("Packet rate"), preview.c_str())) {
                for (int hz : {0, flrc, 500, 333, 250, 150, 100, 50, 25}) {
                    const std::string label = rateLabel(hz);
                    if (ImGui::Selectable(label.c_str(), S.elrsRateHz == hz)) {
                        S.elrsRateHz = hz;
                        a.engine.rclink().setElrsRateHz(hz);
                    }
                }
                ImGui::EndCombo();
            }
            flowNext(10 * gUi);
            ImGui::TextDisabled("%s  |  %s ≤ %d  |  %.0f MHz / 8 Msps", S.elrsRateHz == flrc ? "F1000 / F500 / D500 / D250" :
                                S.elrsRateHz ? "LoRa" : "LoRa + GFSK + FLRC",
                                tr("Channels"), S.elrsRateHz ? 8 : 4, domains[selected].tuneHz() / 1e6);
            flowNext(10 * gUi);
        }
    }
    if (ImGui::TreeNodeEx(trw("Advanced"), ImGuiTreeNodeFlags_SpanAvailWidth)) {
        if (mask & dect2::rclink::Elrs) {
            ImGui::SetNextItemWidth(220 * gUi);
            if (ImGui::InputTextWithHint("##rcphrase", tr("Binding phrase or UID: (optional)"), S.phrase, sizeof S.phrase, ImGuiInputTextFlags_Password)) {
                S.invalidUid = std::string_view(S.phrase).starts_with(dect2::rclink::kUidPrefix) && !dect2::rclink::parseElrsUid(S.phrase);
                a.engine.rclink().setBindingPhrase(S.phrase);
            }
            if (ImGui::IsItemHovered()) wrapTooltip(380 * gUi, tr("Enter your ExpressLRS binding phrase or paste your binding UID as UID:1,2,3,4,5,6 to see RC channels. The binding stays in memory only."));
            if (S.invalidUid) helpHint(tr("Invalid UID"), tr("After UID: enter six comma-separated numbers from 0 to 255."));
        }
        if (mask & dect2::rclink::Sik) {
            static const int rates[] = {0, 2, 4, 8, 16, 19, 24, 32, 48, 64, 96, 128, 192, 250};
            char lb[32]; snprintf(lb, sizeof lb, S.air ? "%d kbit/s" : "%s", S.air ? S.air : 0); if (!S.air) snprintf(lb, sizeof lb, "%s", tr("Auto"));
            ImGui::SetNextItemWidth(120 * gUi);
            if (ImGui::BeginCombo(tr("Air speed"), lb)) {
                for (int r : rates) {
                    char t[32]; if (r) snprintf(t, sizeof t, "%d kbit/s", r); else snprintf(t, sizeof t, "%s", tr("Auto"));
                    if (ImGui::Selectable(t, r == S.air)) { S.air = r; a.engine.rclink().setSikAirRate(r); }
                }
                ImGui::EndCombo();
            }
        }
        ImGui::TreePop();
    }
    flowEnd();
}

void framesView(App& a) {
    const auto& fr = a.rx.rclink.frames;
    if (!ImGui::BeginTable("##rcf", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV, ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("UTC"); ImGui::TableSetupColumn(tr("Link")); ImGui::TableSetupColumn(tr("Who")); ImGui::TableSetupColumn(tr("Type"));
    ImGui::TableSetupColumn(tr("Content"), ImGuiTableColumnFlags_WidthStretch); ImGui::TableSetupColumn(tr("MHz")); ImGui::TableSetupColumn("SNR");
    tablew::headersRow();
    ImGui::PushFont(a.mono, 0);
    for (const auto& f : fr) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::TextDisabled("%s", dect2::timefmt::clock(f.utc).c_str());
        ImGui::TableNextColumn(); ImGui::Text("%s", dect2::rclink::protoName(f.proto));
        ImGui::TableNextColumn(); ImGui::Text("%s", f.id.c_str());
        ImGui::TableNextColumn(); ImGui::Text("%s", f.type.c_str());
        ImGui::TableNextColumn(); ImGui::TextUnformatted(f.encrypted ? (f.detail + "  [" + tr("structure only") + "]").c_str() : f.detail.c_str());
        if (f.proto == dect2::rclink::Elrs && ImGui::IsItemHovered() && ImGui::BeginTooltip()) {
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 42);
            ImGui::TextUnformatted(f.detail.c_str());
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
        ImGui::TableNextColumn(); ImGui::Text("%.3f", f.freqHz / 1e6);
        ImGui::TableNextColumn(); ImGui::Text("%.0f", f.snrDb);
    }
    ImGui::PopFont();
    ImGui::EndTable();
}

void linksView(App& a) {
    const auto& dv = a.rx.rclink.devices;
    if (!ImGui::BeginTable("##rcd", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV, ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Link")); ImGui::TableSetupColumn(tr("Who")); ImGui::TableSetupColumn(tr("Last"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn(tr("Position")); ImGui::TableSetupColumn(tr("Heard"));
    tablew::headersRow();
    ImGui::PushFont(a.mono, 0);
    for (const auto& d : dv) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::Text("%s", dect2::rclink::protoName(d.proto));
        ImGui::TableNextColumn(); ImGui::Text("%s", d.id.c_str());
        ImGui::TableNextColumn(); ImGui::Text("%s: %s", d.lastType.c_str(), d.lastDetail.c_str());
        ImGui::TableNextColumn(); if (d.hasPos) ImGui::Text("%.5f %.5f %.0f m", d.lat, d.lon, d.altM);
        ImGui::TableNextColumn(); ImGui::TextDisabled("%s, %llux", dect2::timefmt::clock(d.lastSeen).c_str(), (unsigned long long)d.count);
    }
    ImGui::PopFont();
    ImGui::EndTable();
    if (dv.empty()) ImGui::TextDisabled("%s", tr("no links heard yet"));
}

void mapTab(App& a) {
    const ImVec2 size = ImGui::GetContentRegionAvail(), p0 = ImGui::GetCursorScreenPos();
    if (S.mapFit)
        for (const auto& d : a.rx.rclink.devices) if (d.hasPos) { S.map.lat = d.lat; S.map.lon = d.lon; S.map.zoom = 13; S.mapFit = false; break; }
    adsbmap::draw(S.map, size);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), true);
    for (const auto& d : a.rx.rclink.devices) {
        if (!d.hasPos) continue;
        const ImVec2 q = adsbmap::project(d.lat, d.lon);
        dl->AddCircleFilled(q, 6 * gUi, IM_COL32(230, 150, 60, 255), 20);
        dl->AddCircle(q, 6 * gUi, IM_COL32(20, 24, 26, 220), 20, 1.2f);
        if (adsbmap::labelsAt(S.map.zoom, false)) dl->AddText(ImVec2(q.x + 10 * gUi, q.y - 7 * gUi), IM_COL32(230, 233, 236, 255), d.id.c_str());
    }
    dl->PopClipRect();
}

void sample(const App& a) {
    if (!live(a)) return;
    const dect2::RcTelemetry& t = a.rx.rclink;
    if (t.mavVoltN != S.voltN) { S.voltN = t.mavVoltN; S.volt.add(t.timeSec, (float)t.mavVoltV); }
    if (t.mavAltN != S.altN) { S.altN = t.mavAltN; S.alt.add(t.timeSec, (float)t.mavAltM); }
    S.link.add(t.timeSec, (float)t.state);
}

void trendsView(App& a) {
    const dect2::RcTelemetry& t = a.rx.rclink;
    chart(tr("Battery voltage (V)"), S.volt.values(), FLT_MAX, FLT_MAX);
    chart(tr("Altitude above home (m)"), S.alt.values(), FLT_MAX, FLT_MAX);
    chart(tr("Link state (0 none, 1 heard, 2 decoded)"), S.link.values(), 0.f, 2.f);
    chart(tr("ExpressLRS valid packets per second"), t.elrsPerSec, 0.f, FLT_MAX);
    ImGui::Text("%s: %llu   %s: %llu", tr("Valid ExpressLRS packets"), (unsigned long long)t.elrsValid, tr("Lost (bad CRC)"), (unsigned long long)t.elrsInvalid);
}

const char* channelMode(const dect2::rclink::ElrsChannels& c) {
    using C = dect2::rclink::ElrsChannels;
    switch (c.mode) {
    case C::Hybrid: return "Hybrid";
    case C::Wide: return "Wide";
    case C::Full16: return "Full 16";
    case C::Full12: return "Full 12";
    case C::Full:
        if (c.count > 9) return c.version == 3 ? "Full 12 + AUX1" : "Full 12";
        return c.version == 3 ? "Full 8/12 + AUX1" : "Full 8/12";
    case C::Legacy: return "Legacy";
    default: return "--";
    }
}

void channelTable(const dect2::RcDevice& dev, double now) {
    const auto& c = dev.channels;
    const int received = (int)std::count_if(c.maxima.begin(), c.maxima.end(), [](int x) { return x > 0; });
    const bool uncertain = c.mode == dect2::rclink::ElrsChannels::Unknown ||
                           (c.mode == dect2::rclink::ElrsChannels::Full && c.count <= 9);
    const std::string total = uncertain ? "?" : std::to_string(c.count);
    ImGui::Text("%s %s    OTA %d    %s", tr("Link"), dev.id.c_str(), c.version, channelMode(c));
    flowNext(14 * gUi);
    ImGui::Text("%s %d/%s", tr("RC channels"), received, total.c_str());
    flowEnd();
    auto flag = [&](const char* label, int value, double time) {
        if (value < 0) return;
        ImGui::BeginDisabled(now - time > 3);
        ImGui::Text("%s %d", label, value);
        ImGui::EndDisabled();
        flowNext(14 * gUi);
    };
    flag("AUX1", c.aux1, dev.lastRcTime);
    flag("ARM", c.armed, dev.lastRcTime);
    flag("ACK", c.ack, dev.ackTime);
    flag(tr("TX power index"), c.power, dev.powerTime);
    flowBreak();
    if (!ImGui::BeginTable("##elrsChannels", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) return;
    ImGui::TableSetupColumn("CH");
    ImGui::TableSetupColumn(tr("Raw"));
    ImGui::TableSetupColumn(tr("Value"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn(tr("Age"));
    ImGui::TableHeadersRow();
    for (int i = 0; i < c.count; ++i) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::Text("CH%d", i + 1);
        ImGui::TableNextColumn();
        if (!c.maxima[i]) {
            ImGui::TextDisabled("--");
            continue;
        }
        const double age = std::max(0., now - dev.channelTimes[i]);
        ImGui::BeginDisabled(age > 3);
        ImGui::Text("%d / %d", c.values[i], c.maxima[i]);
        ImGui::TableNextColumn();
        float position = (float)c.values[i] / c.maxima[i];
        if (c.mode == dect2::rclink::ElrsChannels::Hybrid && c.maxima[i] == 7) {
            // Positions 6 and 7 both encode the centre of a three-way switch.
            constexpr float positions[] = {0, .275f, .425f, .575f, .725f, 1, .5f, .5f};
            position = positions[c.values[i]];
        }
        ImGui::ProgressBar(position, ImVec2(-FLT_MIN, ImGui::GetTextLineHeight()), "");
        ImGui::TableNextColumn();
        if (age > 3) ImGui::Text("%s %.1f s", tr("Stale"), age);
        else ImGui::Text("%.0f ms", age * 1000);
        ImGui::EndDisabled();
    }
    ImGui::EndTable();
}

void channelsView(const dect2::RcTelemetry& t) {
    if (!t.phraseSet) {
        helpHint(tr("Binding required"), tr("Enter your ExpressLRS binding phrase or UID in Advanced to see RC channels."));
        return;
    }
    bool found = false;
    for (const auto& dev : t.devices) {
        if (dev.proto != dect2::rclink::Elrs) continue;
        if (!dev.channels.count && dev.linkStats.empty() && dev.telemetry.empty()) continue;
        if (found) ImGui::Separator();
        found = true;
        ImGui::PushID(dev.id.c_str());
        if (dev.channels.count) channelTable(dev, t.timeSec);
        else ImGui::Text("%s %s", tr("Link"), dev.id.c_str());
        auto report = [&](const std::string& text, double time) {
            if (text.empty()) return;
            const double age = std::max(0., t.timeSec - time);
            ImGui::BeginDisabled(age > 3);
            ImGui::PushTextWrapPos(0);
            ImGui::Text("%s  (%.1f s)", text.c_str(), age);
            ImGui::PopTextWrapPos();
            ImGui::EndDisabled();
        };
        report(dev.linkStats, dev.statsTime);
        report(dev.telemetry, dev.telemetryTime);
        ImGui::PopID();
    }
    if (!found) ImGui::TextDisabled("%s", tr("Waiting for data."));
}

void tab(App& a) {
    sample(a);
    banner(a);
    ImGui::Spacing();
    if (a.rx.rclink.protocols & dect2::rclink::Elrs)
        subNav("rcv", S.view, {"Links", "Frames", "Map", "Trends", "RC channels"});
    else {
        if (S.view == 4) S.view = 0;
        subNav("rcv", S.view, {"Links", "Frames", "Map", "Trends"});
    }
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? tr("starting") : tr("stopped")); return; }
    if (S.view == 0) linksView(a);
    else if (S.view == 1) framesView(a);
    else if (S.view == 2) mapTab(a);
    else if (S.view == 4) channelsView(a.rx.rclink);
    else trendsView(a);
}

void list(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? tr("starting") : tr("stopped")); return; }
    const auto& dv = a.rx.rclink.devices;
    if (!ImGui::BeginTable("##rcl", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit, ImVec2(0, ImGui::GetContentRegionAvail().y))) return;
    ImGui::TableSetupColumn(tr("Who")); ImGui::TableSetupColumn(tr("Heard"), ImGuiTableColumnFlags_WidthStretch);
    for (const auto& d : dv) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::PushFont(a.mono, 0); ImGui::Text("%s", d.id.c_str()); ImGui::PopFont();
        ImGui::TableNextColumn(); ImGui::TextDisabled("%s, %llux", dect2::timefmt::clock(d.lastSeen).c_str(), (unsigned long long)d.count);
    }
    ImGui::EndTable();
}

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? tr("starting") : tr("stopped")); return; }
    const dect2::RcTelemetry& t = a.rx.rclink;
    auto kv = [&](const char* k, const char* fmt, auto... v) { ImGui::TextDisabled("%s", tr(k)); kvColumn(130 * gUi); ImGui::PushFont(a.mono, 0); ImGui::PushTextWrapPos(0); ImGui::Text(tr(fmt), v...); ImGui::PopTextWrapPos(); ImGui::PopFont(); };
    kv(tr("state"), "%s", dect2::rcSummary(t).c_str());
    kv(tr("frames"), "%llu", (unsigned long long)t.blocksOk);
    kv(tr("bursts"), "%llu", (unsigned long long)t.bursts);
    kv(tr("LoRa preambles"), "%llu", (unsigned long long)t.loraPreambles);
    kv(tr("input"), "%.3f Msps", t.inputRate / 1e6);
    kv(tr("signal time"), "%.1f s", t.timeSec);
}

void status(App& a) {
    const bool run = a.engine.running(), on = live(a);
    StatusPanel panel;
    statusIqLamp(a);
    lamp(tr("Burst"), !on ? 0 : a.rx.rclink.state >= 1 ? 1 : 0); flowNext(10 * gUi);
    lamp(tr("Frame"), !on ? 0 : a.rx.rclink.dataValid ? 1 : 0); flowNext(10 * gUi);
    ImGui::TextDisabled("|"); flowNext(10 * gUi);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", tr("State")); ImGui::SameLine(0, 5 * gUi);
    ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(!on ? (run ? tr("starting") : tr("stopped")) : dect2::rcSummary(a.rx.rclink).c_str()); ImGui::PopFont();
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = "RC and mesh links";
    if (live(a)) l2 = dect2::rcSummary(a.rx.rclink);
}

} // namespace

extern const ModeUi kRcLinkUi;
const ModeUi kRcLinkUi = {
    .sideTitle = "LINKS",
    .tabName = "Links",
    .tabIcon = Ic::Radio,
    .tab = tab,
    .receiver = receiver,
    .list = list,
    .status = status,
    .summary = summary,
    .tick = nullptr,
};
