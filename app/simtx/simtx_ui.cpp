// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See simtx_ui.h.
#include "simtx_ui.h"
#include "../app.h"
#include "../gfx/plot.h"
#include "../i18n/i18n.h"
#include "../panels/tx_state.h"
#include "../platform/platform.h"
#include "../ui/theme.h"
#include "../ui/ui_common.h"
#include "dect2/net/netradio.h"
#include "dect2/net/simtx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

struct State {
    bool on = false;
    std::string prevRadio;                 // the receiver's radio before SimTX (by name)
    int prevDest = 0;                      // the transmit destination before SimTX
    bool prevSimtx = false;
    std::string prevHost;
    dect2::simtx::StationPoller poll;
};
State& st() { static State s; return s; }

std::string serverHost() { return plat::prefs().getS("simtx.host", dect2::simtx::kDefaultHost); }
int serverPort() { return (int)plat::prefs().getI("simtx.port", dect2::simtx::kDefaultPort); }

int simtxIndex(const App& a) {
    for (int i = 0; i < (int)a.devices.size(); i++) if (a.devices[i].board == "simtx") return i;
    return -1;
}

// the receiver's place in the game: the station's callsign and position unless the radio settings say otherwise
void fillSite(App& a) {
    auto& r = a.tune.radio;
    const auto& p = plat::prefs();
    if (r.find("call") == r.end() || r["call"].empty()) {
        const std::string c = p.getS("ham.call", "");
        if (!c.empty()) r["call"] = c;
    }
    const bool noPos = (r.find("lat") == r.end() || atof(r["lat"].c_str()) == 0) && (r.find("lon") == r.end() || atof(r["lon"].c_str()) == 0);
    if (noPos && p.has("adsbLat") && p.has("adsbLon")) {
        char b[32];
        snprintf(b, sizeof b, "%.5f", p.getD("adsbLat", 0)); r["lat"] = b;
        snprintf(b, sizeof b, "%.5f", p.getD("adsbLon", 0)); r["lon"] = b;
    }
}

void turnOn(App& a) {
    State& s = st();
    TxUi& t = ui();
    if (a.devIdx >= 0 && a.devIdx < (int)a.devices.size()) s.prevRadio = a.devices[a.devIdx].name;
    int idx = simtxIndex(a);
    if (idx < 0) { a.devices.push_back(dect2::simtxRadioDevice(serverHost(), serverPort())); idx = (int)a.devices.size() - 1; }
    const bool running = a.engine.running();
    if (running) a.engine.stop();
    a.devIdx = idx;
    a.tune.biasTee = false;
    fillSite(a);
    if (running) startReceiver(a);
    // Transmit goes into the SimTX app on this computer (its GNU Radio IQ input)
    s.prevDest = t.destKind; s.prevSimtx = t.netSimtx; s.prevHost = t.netHost;
    t.destKind = 2; t.netSimtx = true; t.netUdp = false;
    snprintf(t.netHost, sizeof t.netHost, "%s", plat::prefs().getS("simtx.txHost", "127.0.0.1").c_str());
    s.poll.start(serverHost(), serverPort(), 10);
    s.on = true;
}

void turnOff(App& a) {
    State& s = st();
    TxUi& t = ui();
    s.poll.stop();
    t.destKind = s.prevDest; t.netSimtx = s.prevSimtx;
    if (!s.prevHost.empty()) snprintf(t.netHost, sizeof t.netHost, "%s", s.prevHost.c_str());
    int idx = -1;
    for (int i = 0; i < (int)a.devices.size(); i++) if (a.devices[i].name == s.prevRadio && a.devices[i].board != "simtx") { idx = i; break; }
    const bool running = a.engine.running();
    if (running) a.engine.stop();
    a.devIdx = idx >= 0 ? idx : 0;
    a.devicesDirty = true;   // the list is made again, without the SimTX entry
    if (running && idx >= 0) startReceiver(a);
    s.on = false;
}

void transmittersPopup(App& a) {
    State& s = st();
    const auto marks = s.poll.marks();
    ImGui::TextDisabled("%s", s.poll.status().c_str());
    if (marks.empty()) { ImGui::TextDisabled("%s", tr("Nobody transmits in SimTX right now.")); return; }
    ImGui::Separator();
    for (size_t i = 0; i < marks.size() && i < 200; i++) {
        const auto& m = marks[i];
        char b[160];
        snprintf(b, sizeof b, "%12.4f MHz  %-10s %-8s %s##stx%zu", m.frequencyHz / 1e6, m.callsign.empty() ? "?" : m.callsign.c_str(), m.modulation.c_str(),
                 m.powerW > 0 ? (std::to_string((int)std::lround(m.powerW)) + " W").c_str() : "", i);
        if (ImGui::Selectable(b)) tuneFreq(a, m.frequencyHz / 1e6);
        if (ImGui::IsItemHovered() && !m.station.empty()) ImGui::SetTooltip("%s", m.station.c_str());
    }
}

} // namespace

bool simtxOn() { return st().on; }
std::vector<dect2::simtx::TxMark> simtxMarks() { return st().on ? st().poll.marks() : std::vector<dect2::simtx::TxMark>{}; }

void simtxSwitch(App& a) {
    State& s = st();
    if (s.on) {
        const int idx = simtxIndex(a);
        if (idx < 0 && !a.devicesDirty) a.devices.push_back(dect2::simtxRadioDevice(serverHost(), serverPort()));   // a rescan dropped it
        if (idx >= 0 && a.devIdx == idx) fillSite(a);
        else if (idx >= 0 && a.devIdx != idx) { s.on = false; s.poll.stop(); }   // another radio was picked by hand: back to Real
    }
    const bool txBusy = ui().session.running();
    ImGui::SameLine(0, 10 * gUi);
    ImGui::BeginGroup();
    const float h = ImGui::GetFrameHeight();
    const char* labels[2] = {tr("Real"), "SimTX"};
    ImGui::BeginDisabled(txBusy);
    for (int i = 0; i < 2; i++) {
        if (i) ImGui::SameLine(0, 1);
        const bool sel = (i == 1) == s.on;
        if (sel) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        if (ImGui::Button(labels[i], ImVec2(0, h)) && !sel) { if (i == 1) turnOn(a); else turnOff(a); }
        if (sel) ImGui::PopStyleColor();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", txBusy ? tr("Stop transmitting first.")
                                    : i == 0 ? tr("Real: your own radio, and Transmit goes where you set it.")
                                             : tr("SimTX: receive what the SimTX game world hears at your station's place, see who transmits there, "
                                                  "and send Transmit into the SimTX app on this computer. Nothing goes on the air."));
    }
    ImGui::EndDisabled();
    if (s.on) {
        ImGui::SameLine(0, 4 * gUi);
        const size_t n = s.poll.marks().size();
        char b[48];
        snprintf(b, sizeof b, "%zu on air##stxlist", n);
        if (ImGui::Button(b, ImVec2(0, h))) ImGui::OpenPopup("##simtxtx");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Who transmits in SimTX now: click one to tune to it."));
        if (ImGui::BeginPopup("##simtxtx")) { transmittersPopup(a); ImGui::EndPopup(); }
    }
    ImGui::EndGroup();
}

void simtxLayer(App& a, bool labels) {
    (void)a;
    if (!st().on) return;
    const auto marks = st().poll.marks();
    if (marks.empty()) return;
    const plt::Rect lim = plt::GetPlotLimits();
    std::vector<double> xs;
    for (const auto& m : marks) { const double f = m.frequencyHz / 1e6; if (f >= lim.X.Min && f <= lim.X.Max) xs.push_back(f); }
    if (xs.empty()) return;
    plt::Spec ms; ms.LineColor = ImVec4(1.f, 0.62f, 0.2f, labels ? 0.7f : 0.4f); ms.LineWeight = 1.5f;
    plt::PlotInfLines("##simtxmarks", xs.data(), (int)xs.size(), ms);
    if (!labels) return;
    size_t i = 0;
    for (const auto& m : marks) {
        const double f = m.frequencyHz / 1e6;
        if (f < lim.X.Min || f > lim.X.Max) continue;
        const std::string lb = (m.callsign.empty() ? std::string("?") : m.callsign) + (m.modulation.empty() ? "" : " " + m.modulation);
        plt::PlotText(lb.c_str(), f, lim.Y.Max, ImVec2(0, 16 * gUi + (float)(i++ % 3) * ImGui::GetTextLineHeight()));
    }
}
