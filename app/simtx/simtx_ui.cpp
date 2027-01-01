// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See simtx_ui.h.
#include "simtx_ui.h"
#include "../app.h"
#include "../gfx/plot.h"
#include "../i18n/i18n.h"
#include "../panels/tx_state.h"
#include "../platform/platform.h"
#include "../ui/kit/theme_tokens.h"
#include "../ui/theme.h"
#include "../ui/ui_common.h"
#include "dect2/net/netradio.h"
#include "dect2/net/simtx.h"
#include "dect2/net/simtx_account.h"
#include "dect2/engine/updater.h"
#include "dect2/common/incognito.h"
#include "dect2/voicekeys/key_persist.h"
#include "../platform/keychain.h"
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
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
    // the SimTX account (optional): sign-in, the server directory, the user's stations
    dect2::simtx::Account acct;
    bool acctInit = false;
    std::mutex mu;                                     // guards the fields below (written by the worker threads)
    std::atomic<bool> busy{false};
    std::string msg;                                   // the last sign-in / list message
    dect2::simtx::DeviceAuth login;                    // a sign-in waiting for the browser (userCode not empty)
    std::vector<dect2::simtx::ServerEntry> servers;
    std::vector<dect2::simtx::StationEntry> stations;
    bool listsLoaded = false;
};
State& st() { static State s; return s; }

constexpr const char* kSecret = "simtx.refresh";

void initAccount() {
    State& s = st();
    if (s.acctInit) return;
    s.acctInit = true;
    if (!dect2::incognito::active() && !dect2::voicekeys::haveSecretProvider()) plat::installKeychainProvider();
    s.acct.loadRefresh = [] {
        std::vector<uint8_t> v;
        return dect2::voicekeys::secretGet(kSecret, v) ? std::string(v.begin(), v.end()) : std::string();
    };
    s.acct.saveRefresh = [](const std::string& r) {   // the OS keychain only; without one the sign-in lasts until OnAir closes
        if (r.empty()) dect2::voicekeys::secretDel(kSecret);
        else if (!dect2::incognito::active()) dect2::voicekeys::secretSet(kSecret, std::vector<uint8_t>(r.begin(), r.end()));
    };
    // a station-bound receiver asks for its single-use ticket when it connects
    dect2::simtx::setTicketProvider([](const std::string& host, int port, const std::string& station, const std::string& antenna, std::string& ticket, std::string& err) {
        State& s = st();
        std::vector<dect2::simtx::ServerEntry> sv;
        { std::lock_guard<std::mutex> lk(s.mu); sv = s.servers; }
        if (sv.empty() && !s.acct.servers(sv, err)) return false;
        for (const auto& e : sv) if (e.host == host && e.port == port) return s.acct.gameTicket(e.id, "receiver", station, antenna, ticket, err);
        err = "the server " + host + ":" + std::to_string(port) + " is not in your SimTX server list";
        return false;
    });
}

void setMsg(const std::string& m) { State& s = st(); std::lock_guard<std::mutex> lk(s.mu); s.msg = m; }

// the server directory and the user's stations, in the background
void loadLists() {
    State& s = st();
    if (s.busy.exchange(true)) return;
    std::thread([] {
        State& s = st();
        std::vector<dect2::simtx::ServerEntry> sv;
        std::vector<dect2::simtx::StationEntry> stn;
        std::string err;
        const bool ok1 = s.acct.servers(sv, err);
        const bool ok2 = ok1 && s.acct.stations(stn, err);
        {
            std::lock_guard<std::mutex> lk(s.mu);
            if (ok1) s.servers = sv;
            if (ok2) s.stations = stn;
            s.listsLoaded = ok1;
            s.msg = ok2 ? "" : err;
        }
        if (ok1 && !sv.empty() && !plat::prefs().has("simtx.host")) {   // no server chosen yet: the first one in the directory
            plat::prefs().setS("simtx.host", sv[0].host);
            plat::prefs().setI("simtx.port", sv[0].port);
        }
        s.busy = false;
    }).detach();
}

void startLogin() {
    State& s = st();
    if (s.busy.exchange(true)) return;
    std::thread([] {
        State& s = st();
        dect2::simtx::DeviceAuth a;
        std::string err;
        if (!s.acct.startLogin(a, err)) { setMsg(err); s.busy = false; return; }
        { std::lock_guard<std::mutex> lk(s.mu); s.login = a; s.msg = ""; }
        dect2::openUrl(a.uriComplete);
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(a.expiresInSec);
        int r = 0;
        while (r == 0 && std::chrono::steady_clock::now() < until) {
            for (int i = 0; i < a.intervalSec * 10; i++) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                std::lock_guard<std::mutex> lk(s.mu);
                if (s.login.userCode.empty()) { s.busy = false; return; }   // cancelled
            }
            r = s.acct.pollLogin(a, err);
        }
        { std::lock_guard<std::mutex> lk(s.mu); s.login = {}; s.msg = r == 1 ? "" : r < 0 ? err : "the sign-in code expired: start again"; }
        s.busy = false;
        if (r == 1) loadLists();
    }).detach();
}

std::string serverHost() { return plat::prefs().getS("simtx.host", dect2::simtx::kDefaultHost); }
int serverPort() { return (int)plat::prefs().getI("simtx.port", dect2::simtx::kDefaultPort); }

int simtxIndex(const App& a) {
    for (int i = 0; i < (int)a.devices.size(); i++) if (a.devices[i].board == "simtx") return i;
    return -1;
}

// The receiver's place in the game is what the user typed under Radio settings, else the centre of Budapest (source_simtx.cpp).
// The user's own location and callsign are never taken from the other settings.
void restartRx(App& a) { if (a.engine.running()) { a.engine.stop(); startReceiver(a); } }

void turnOn(App& a) {
    State& s = st();
    txui::TxUi& t = txui::ui();
    if (a.devIdx >= 0 && a.devIdx < (int)a.devices.size()) s.prevRadio = a.devices[a.devIdx].name;
    int idx = simtxIndex(a);
    if (idx < 0) { a.devices.push_back(dect2::simtxRadioDevice(serverHost(), serverPort())); idx = (int)a.devices.size() - 1; }
    const bool running = a.engine.running();
    if (running) a.engine.stop();
    a.devIdx = idx;
    a.tune.biasTee = false;
    if (running) startReceiver(a);
    initAccount();
    if (s.acct.signedIn()) loadLists();
    // Transmit goes into the SimTX app on this computer (its GNU Radio IQ input)
    s.prevDest = t.destKind; s.prevSimtx = t.netSimtx; s.prevHost = t.netHost;
    t.destKind = 2; t.netSimtx = true; t.netUdp = false;
    snprintf(t.netHost, sizeof t.netHost, "%s", plat::prefs().getS("simtx.txHost", "127.0.0.1").c_str());
    s.poll.start(serverHost(), serverPort(), 10);
    s.on = true;
}

// Transmit goes back to where it went before SimTX
void restoreTxDest() {
    State& s = st();
    txui::TxUi& t = txui::ui();
    t.destKind = s.prevDest; t.netSimtx = s.prevSimtx;
    if (!s.prevHost.empty()) snprintf(t.netHost, sizeof t.netHost, "%s", s.prevHost.c_str());
}

void turnOff(App& a) {
    State& s = st();
    s.poll.stop();
    restoreTxDest();
    int idx = -1;
    for (int i = 0; i < (int)a.devices.size(); i++) if (a.devices[i].name == s.prevRadio && a.devices[i].board != "simtx") { idx = i; break; }
    const bool running = a.engine.running();
    if (running) a.engine.stop();
    a.devIdx = idx >= 0 ? idx : 0;
    a.devicesDirty = true;   // the list is made again, without the SimTX entry
    if (running && idx >= 0) startReceiver(a);
    s.on = false;
}

void accountPopup(App& a) {
    State& s = st();
    initAccount();
    std::string msg;
    dect2::simtx::DeviceAuth login;
    std::vector<dect2::simtx::ServerEntry> sv;
    std::vector<dect2::simtx::StationEntry> stn;
    { std::lock_guard<std::mutex> lk(s.mu); msg = s.msg; login = s.login; sv = s.servers; stn = s.stations; }
    const bool signedIn = s.acct.signedIn();
    // the server
    const std::string host = serverHost();
    const int port = serverPort();
    ImGui::TextUnformatted(tr("Server"));
    ImGui::SameLine(90 * gUi);
    ImGui::SetNextItemWidth(260 * gUi);
    std::string cur = host + ":" + std::to_string(port);
    for (const auto& e : sv) if (e.host == host && e.port == port) cur = e.name;
    bool moved = false;
    if (ImGui::BeginCombo("##stxsrv", cur.c_str())) {
        for (const auto& e : sv)
            if (ImGui::Selectable(e.name.c_str(), e.host == host && e.port == port)) { plat::prefs().setS("simtx.host", e.host); plat::prefs().setI("simtx.port", e.port); moved = true; }
        if (sv.empty()) ImGui::TextDisabled("%s", tr("Sign in to see the server list, or type an address below."));
        ImGui::EndCombo();
    }
    static char typed[128] = {};
    if (!typed[0]) snprintf(typed, sizeof typed, "%s:%d", host.c_str(), port);
    ImGui::SetNextItemWidth(260 * gUi);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 90 * gUi);
    if (ImGui::InputText("##stxaddr", typed, sizeof typed, ImGuiInputTextFlags_EnterReturnsTrue)) {
        std::string t = typed; const size_t c = t.rfind(':');
        const int p2 = c == std::string::npos ? dect2::simtx::kDefaultPort : atoi(t.c_str() + c + 1);
        if (c != std::string::npos) t.resize(c);
        if (!t.empty() && p2 > 0 && p2 < 65536) { plat::prefs().setS("simtx.host", t); plat::prefs().setI("simtx.port", p2); moved = true; }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Another server's address (host:port), then Enter."));
    if (moved) {   // the receiver and the transmitter list follow the new server
        typed[0] = 0;
        const int idx = simtxIndex(a);
        if (idx >= 0) a.devices[idx] = dect2::simtxRadioDevice(serverHost(), serverPort());
        s.poll.start(serverHost(), serverPort(), 10);
        restartRx(a);
    }
    ImGui::Separator();
    // the account
    if (!login.userCode.empty()) {
        ImGui::TextUnformatted(tr("In your browser, approve this code:"));
        ImGui::Text("   %s", login.userCode.c_str());
        if (ImGui::SmallButton(tr("Open the page again"))) dect2::openUrl(login.uriComplete);
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Cancel"))) { std::lock_guard<std::mutex> lk(s.mu); s.login = {}; }
    } else if (!signedIn) {
        ImGui::BeginDisabled(s.busy.load());
        if (ImGui::Button(tr("Sign in to SimTX"))) startLogin();
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::TextDisabled("%s", tr("(optional: to receive at your own stations)"));
    } else {
        ImGui::TextUnformatted(tr("Signed in to SimTX"));
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Refresh"))) loadLists();
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Sign out"))) {
            s.acct.signOut();
            { std::lock_guard<std::mutex> lk(s.mu); s.stations.clear(); s.servers.clear(); }
            if (a.tune.radio.erase("station")) { a.tune.radio.erase("antennaId"); restartRx(a); }
        }
        if (!s.listsLoaded && !s.busy) loadLists();
        // where the receiver stands: anywhere (ad-hoc) or one of the user's stations, with one of its antennas
        const std::string curSt = a.tune.radio.count("station") ? a.tune.radio["station"] : "";
        std::string curName = tr("Anywhere (the place in Radio settings)");
        const dect2::simtx::StationEntry* chosen = nullptr;
        for (const auto& e : stn) if (e.id == curSt) { curName = e.name + " (" + e.callsign + ")"; chosen = &e; }
        ImGui::TextUnformatted(tr("Receive at"));
        ImGui::SameLine(90 * gUi);
        ImGui::SetNextItemWidth(260 * gUi);
        if (ImGui::BeginCombo("##stxst", curName.c_str())) {
            if (ImGui::Selectable(tr("Anywhere (the place in Radio settings)"), curSt.empty()) && !curSt.empty()) { a.tune.radio.erase("station"); a.tune.radio.erase("antennaId"); restartRx(a); }
            for (const auto& e : stn) {
                const std::string nm = e.name + " (" + e.callsign + ")" + (e.kind == "SATELLITE" ? " - satellite" : "");
                if (ImGui::Selectable(nm.c_str(), e.id == curSt) && e.id != curSt) {
                    a.tune.radio["station"] = e.id;
                    a.tune.radio["antennaId"] = e.antennas.empty() ? "" : e.antennas[0].id;
                    restartRx(a);
                }
            }
            ImGui::EndCombo();
        }
        if (chosen && !chosen->antennas.empty()) {
            const std::string curAnt = a.tune.radio.count("antennaId") ? a.tune.radio["antennaId"] : "";
            std::string an = chosen->antennas[0].name;
            for (const auto& n : chosen->antennas) if (n.id == curAnt) an = n.name;
            ImGui::TextUnformatted(tr("Antenna"));
            ImGui::SameLine(90 * gUi);
            ImGui::SetNextItemWidth(260 * gUi);
            if (ImGui::BeginCombo("##stxant", an.c_str())) {
                for (const auto& n : chosen->antennas) {
                    char b[160];
                    snprintf(b, sizeof b, "%s (%s, %.0f m)", n.name.c_str(), n.type.c_str(), n.heightM);
                    if (ImGui::Selectable(b, n.id == curAnt) && n.id != curAnt) { a.tune.radio["antennaId"] = n.id; restartRx(a); }
                }
                ImGui::EndCombo();
            }
        }
    }
    if (!msg.empty()) ImGui::TextColored(pal::badRed(), "%s", msg.c_str());
    // credit: SimTX is the SimTX team's world; their app is how players transmit
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("SimTX is made by the SimTX team. Thank you for letting OnAir join your world."));
    ImGui::TextDisabled("%s", tr("To transmit and run your own stations, get the SimTX app:"));
    ImGui::SameLine();
    if (ImGui::SmallButton("simtx.net")) dect2::openUrl("https://simtx.net");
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

void simtxSwitch(App& a, float rowH) {
    State& s = st();
    if (s.on) {
        const int idx = simtxIndex(a);
        if (idx < 0 && !a.devicesDirty) a.devices.push_back(dect2::simtxRadioDevice(serverHost(), serverPort()));   // a rescan dropped it
        if (idx >= 0 && a.devIdx != idx) { s.on = false; s.poll.stop(); restoreTxDest(); }   // another radio was picked by hand: back to Real
    }
    const bool txBusy = txui::ui().session.running();
    const kit::Tokens& t = kit::tokens();
    const char* const names[2] = {tr("Real"), "SimTX"};
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    float x = o.x;
    ImGui::PushID("simtx");
    ImGui::BeginDisabled(txBusy);
    for (int i = 0; i < 2; i++) {
        const ImVec2 ts = ImGui::CalcTextSize(names[i]);
        const float w = std::floor(ts.x + 20 * gUi);
        const ImVec2 p(x, o.y), p1(x + w, o.y + rowH);
        ImGui::SetCursorScreenPos(p);
        const bool sel = (i == 1) == s.on;
        const bool clicked = ImGui::InvisibleButton(names[i], ImVec2(w, rowH));   // the name is for the screen reader
        const bool hot = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
        if (hot)
            ImGui::SetTooltip("%s", txBusy ? tr("Stop transmitting first.")
                                    : i == 0 ? tr("Real: your own radio, and Transmit goes where you set it.")
                                             : tr("SimTX: receive what the SimTX game world hears at your station's place, see who transmits there, and send Transmit into the SimTX app on this computer. Nothing goes on the air."));
        if (sel || hot) dl->AddRectFilled(p, p1, kit::u32(sel ? t.bg3 : t.bg2));
        dl->AddText(ImVec2(p.x + std::floor((w - ts.x) * 0.5f), p.y + std::floor((rowH - ts.y) * 0.5f)), kit::u32(sel ? t.text : t.textDim), names[i]);
        if (ImGui::IsItemFocused() && ImGui::GetIO().NavVisible) dl->AddRect(p, p1, kit::u32(t.accent));
        if (clicked && !sel) { if (i == 1) turnOn(a); else turnOff(a); }
        x += w;
    }
    ImGui::EndDisabled();
    if (s.on) {   // the count stands apart from the switch: a divider and room either side (it sat cramped against it)
        dl->AddLine(ImVec2(x + 8 * gUi, o.y + rowH * 0.25f), ImVec2(x + 8 * gUi, o.y + rowH * 0.75f), kit::u32(t.border));
        ImGui::SetCursorScreenPos(ImVec2(x + 16 * gUi, o.y));
    } else ImGui::SetCursorScreenPos(ImVec2(x + 8 * gUi, o.y));
    if (s.on) {
        char b[64];
        snprintf(b, sizeof b, "%zu on air##stxlist", s.poll.marks().size());
        if (ImGui::BeginMenu(b)) {
            transmittersPopup(a);
            ImGui::Separator();
            if (ImGui::BeginMenu(tr("SimTX settings"))) { accountPopup(a); ImGui::EndMenu(); }
            ImGui::EndMenu();
        }
    }
    ImGui::PopID();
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
    plt::Spec ms; ms.LineColor = pal::warnAmber(); ms.LineColor.w = labels ? 0.7f : 0.4f; ms.LineWeight = 1.5f;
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
