// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The view itself: the connect question, the station form, and one screen with the frequency, bands, stations, spectrum, map and transmit.
#include "dect2/net/netgate.h"
#include "skywave_internal.h"
#include "../adsb/adsb_map.h"
#include "../general/general_panels.h"
#include "../ui/kit/theme_tokens.h"
#include "../ui/ui2_internal.h"
#include "../ui/view_switch.h"
#include "dect2/general/general_rx.h"
#include "dect2/geo/maidenhead.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

bool& skyViewFlag() {
    static bool v = getenv("DECT2_SKYVIEW") != nullptr;
    return v;
}

namespace skyui {
namespace {

void openStation() {
    State& s = st();
    s.edit = s.setup;
    snprintf(s.call, sizeof s.call, "%s", s.edit.callsign.c_str());
    snprintf(s.grid, sizeof s.grid, "%s", s.edit.grid.c_str());
    s.editStation = true;
}

// the station form: a copy, applied by Save
void setupScreen() {
    State& s = st();
    const float formW = std::min(320 * gUi, ImGui::GetContentRegionAvail().x * 0.42f);
    ImGui::BeginChild("##skyform", ImVec2(formW, 0));
    ImGui::SeparatorText(tr("Your station"));
    auto label = [](const char* t) { ImGui::TextDisabled("%s", t); ImGui::SetNextItemWidth(-1); };
    label(tr("Callsign"));
    if (ImGui::InputText("##call", s.call, sizeof s.call, ImGuiInputTextFlags_CharsUppercase)) s.edit.callsign = s.call;
    label(tr("Grid square (or click the map)"));
    if (ImGui::InputText("##grid", s.grid, sizeof s.grid)) s.edit.grid = s.grid;
    const bool placed = dect2::fromMaidenhead(s.edit.grid, s.edit.lat, s.edit.lon);
    const char* antIds[] = {"dipole", "vertical", "yagi3", "longwire"};
    const char* ants[] = {tr("Half-wave dipole"), tr("Vertical"), tr("3-element Yagi"), tr("Long wire")};
    const char* noiseIds[] = {"city", "residential", "rural", "quiet"};
    const char* noises[] = {tr("City"), tr("Residential"), tr("Rural"), tr("Very quiet")};
    auto pick = [&](const char* id, std::string& value, const char* const* ids, const char* const* names) {
        int i = 0;
        for (int k = 0; k < 4; k++) if (value == ids[k]) i = k;
        if (ImGui::Combo(id, &i, names, 4)) value = ids[i];
    };
    label(tr("Antenna")); pick("##ant", s.edit.antenna, antIds, ants);
    label(tr("Local noise")); pick("##noise", s.edit.noise, noiseIds, noises);
    if (ImGui::TreeNode(trw("Advanced"))) {
        float h = (float)s.edit.antennaHeightM, az = (float)s.edit.antennaAzimuthDeg;
        label(tr("Antenna height")); if (ImGui::SliderFloat("##h", &h, 2, 40, "%.0f m")) s.edit.antennaHeightM = h;
        label(tr("Antenna direction")); if (ImGui::SliderFloat("##az", &az, 0, 359, "%.0f deg")) s.edit.antennaAzimuthDeg = az;
        ImGui::TreePop();
    }
    ImGui::Spacing();
    const char* wrong = nullptr;
    if (s.edit.callsign.size() < 3 || s.edit.callsign.size() > 10 || !validCall(s.edit.callsign))
        wrong = tr("Callsign: 3 to 10 letters and digits, at least one letter");
    else if (!placed) wrong = tr("Grid square not recognised");
    const ImVec2 half((ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2, ImGui::GetFrameHeight() * 1.8f);
    ImGui::BeginDisabled(wrong != nullptr);
    ImGui::PushStyleColor(ImGuiCol_Button, kit::tokens().accent);
    ImGui::PushStyleColor(ImGuiCol_Text, kit::tokens().bg0);
    if (ImGui::Button(tr("Save"), half)) {
        if (s.edit.callsign != s.setup.callsign) s.generated = false;
        s.edit.powerW = s.setup.powerW;
        s.edit.rxSite = s.setup.rxSite;
        s.setup = s.edit;
        save();
        if (!s.demo) sw::Client::instance().configure(s.setup);
        s.editStation = false;
    }
    ImGui::PopStyleColor(2);
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button(tr("Cancel"), half)) s.editStation = false;
    if (wrong) { ImGui::PushTextWrapPos(0); ImGui::TextColored(kit::tokens().error, "%s", wrong); ImGui::PopTextWrapPos(); }
    ImGui::EndChild();
    ImGui::SameLine(0, 12 * gUi);
    static adsbmap::View view;
    static bool framed = false;
    if (!framed) { view.zoom = 2; view.lat = placed ? s.edit.lat : 30; view.lon = placed ? s.edit.lon : 15; framed = true; }
    const ImVec2 size = ImGui::GetContentRegionAvail(), p0 = ImGui::GetCursorScreenPos();
    adsbmap::draw(view, size);
    if (ImVec2 c; adsbmap::clickedAt(c)) {
        adsbmap::unproject(c, s.edit.lat, s.edit.lon);
        s.edit.grid = dect2::toMaidenhead(s.edit.lat, s.edit.lon, 6);
        snprintf(s.grid, sizeof s.grid, "%s", s.edit.grid.c_str());
    }
    if (placed) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->PushClipRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), true);
        dl->AddCircleFilled(adsbmap::project(s.edit.lat, s.edit.lon), 6 * gUi, kit::u32(kit::tokens().warn));
        dl->PopClipRect();
    }
}

// frequency, demodulator, S-meter, link
void header(App& a) {
    State& s = st();
    const kit::Tokens& t = kit::tokens();
    const float y = ImGui::GetCursorPosY(), line = ImGui::GetFrameHeight();
    char b[48];
    double mhz = dialHz(a) / 1e6;   // the RX tab's readout: wheel, arrows, typing
    ui2::freqDigitsFor(a, mhz, [&a](double v) { tune(a, std::round(v * 1e6), ""); }, 34.f);
    const float rowY = y + line * 0.5f;
    ImGui::SameLine();
    const int demods[] = {dect2::GenUsb, dect2::GenLsb, dect2::GenAm, dect2::GenCw, dect2::GenNfm};
    const char* names[] = {"USB", "LSB", "AM", "CW", "FM"};
    for (int i = 0; i < 5; i++) {
        ImGui::SameLine(0, i ? 2 * gUi : 14 * gUi); ImGui::SetCursorPosY(rowY);
        const bool sel = generalApiDemod() == demods[i];
        if (sel) { ImGui::PushStyleColor(ImGuiCol_Button, t.accent); ImGui::PushStyleColor(ImGuiCol_Text, t.bg0); }
        if (ImGui::Button(names[i], ImVec2(44 * gUi, 0))) generalApiSetDemod(demods[i]);
        if (sel) ImGui::PopStyleColor(2);
    }
    // S-meter: S1 to S9 in 6 dB steps, then S9+40
    ImGui::SameLine(0, 18 * gUi); ImGui::SetCursorPosY(rowY);
    const float mw = std::clamp(ImGui::GetContentRegionAvail().x * 0.35f, 100 * gUi, 240 * gUi);
    const float f = std::clamp((float)((s.snap.smeterDbm + 127) / 94.0), 0.f, 1.f), s9 = 54.f / 94.f;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float top = p.y + line * 0.3f, bot = p.y + line * 0.7f;
    dl->AddRectFilled(ImVec2(p.x, top), ImVec2(p.x + mw, bot), kit::u32(t.bg3));
    dl->AddRectFilled(ImVec2(p.x, top), ImVec2(p.x + mw * std::min(f, s9), bot), kit::u32(t.ok));
    if (f > s9) dl->AddRectFilled(ImVec2(p.x + mw * s9, top), ImVec2(p.x + mw * f, bot), kit::u32(t.warn));
    dl->AddLine(ImVec2(p.x + mw * s9, top - 3 * gUi), ImVec2(p.x + mw * s9, bot + 3 * gUi), kit::u32(t.textDim));
    ImGui::Dummy(ImVec2(mw, line));
    ImGui::SameLine(); ImGui::SetCursorPosY(rowY);
    ImGui::Text("%.0f dBm", s.snap.smeterDbm);

    // link state and the two station buttons, right aligned
    const bool up = s.snap.link == sw::LinkState::Online;
    if (up) snprintf(b, sizeof b, tr("Online, %d players"), s.snap.playersOnline);
    else snprintf(b, sizeof b, "%s", s.snap.link == sw::LinkState::Connecting || s.snap.link == sw::LinkState::Starting ? tr("Connecting") : tr("Offline"));
    const float pad = ImGui::GetStyle().FramePadding.x * 2, sp = ImGui::GetStyle().ItemSpacing.x;
    const float need = ImGui::CalcTextSize(b).x + ImGui::CalcTextSize(tr("Station")).x + pad + sp;
    ImGui::SameLine();
    const float x = ImGui::GetWindowWidth() - need - ImGui::GetStyle().WindowPadding.x;
    if (x > ImGui::GetCursorPosX()) ImGui::SetCursorPosX(x); else ImGui::NewLine();
    ImGui::SetCursorPosY(rowY);
    ImGui::TextColored(up ? t.ok : t.warn, "%s", b);
    ImGui::SameLine(); ImGui::SetCursorPosY(rowY);
    if (ImGui::Button(tr("Station"))) openStation();
    ImGui::SetCursorPosY(y + line * 2.2f);
    ImGui::Dummy(ImVec2(0, 0));
}

// the made-up callsign, why the link or transmit is not all right, and the last refusal
void messageRows(App& a) {
    State& s = st();
    const kit::Tokens& t = kit::tokens();
    if (s.generated) {
        ImGui::AlignTextToFramePadding();
        ImGui::Text("%s %s", tr("Callsign"), s.setup.callsign.c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Change"))) openStation();
    }
    const sw::LinkState link = s.snap.link;
    const bool up = link == sw::LinkState::Online, dead = link == sw::LinkState::Failed || link == sw::LinkState::Off;
    std::string why;
    if (dead && !s.error.empty()) why = tr(s.error.c_str());
    else if ((!up || !s.snap.canTransmit) && !s.snap.reason.empty()) why = tr(s.snap.reason.c_str());
    else if (dead) why = tr("Skywave stopped.");
    if (up && !why.empty()) why = std::string(tr("Listen only")) + ": " + why;
    if (!why.empty()) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextColored(t.warn, "%s", why.c_str());
        if (dead) { ImGui::SameLine(); if (ImGui::SmallButton(tr("Reconnect"))) reconnect(a); }
        else if (s.snap.reasonCode == "callsign-taken" || s.snap.reasonCode == "callsign-invalid") {
            ImGui::SameLine();
            ImGui::PushID("fix");
            if (ImGui::SmallButton(tr("Change"))) openStation();
            ImGui::PopID();
        }
    }
    if (ImGui::GetTime() < s.noticeUntil && !s.notice.empty() && s.notice != s.snap.reason) ImGui::TextColored(t.warn, "%s", tr(s.notice.c_str()));
}

// both frequencies while split is on
void splitRow(App& a) {
    State& s = st();
    if (s.split.id.empty()) return;
    const kit::Tokens& t = kit::tokens();
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(tr("Split"));
    ImGui::SameLine(0, 16 * gUi); ImGui::TextColored(t.accent, "%s %.4f MHz", tr("DOWN"), dialHz(a) / 1e6);
    ImGui::SameLine(0, 16 * gUi); ImGui::TextColored(t.warn, "%s %.4f MHz", tr("UP"), txHz(a) / 1e6);
    ImGui::SameLine(0, 16 * gUi);
    if (ImGui::Button(tr("Split off"))) { stopTx(); s.split = {}; }
}

void tuneBand(App& a, const sw::Band& b) { tune(a, std::floor((b.lowHz + b.highHz) / 2000) * 1000, b.lowHz < 10e6 ? "lsb" : "usb"); }

void bandRow(App& a) {
    const kit::Tokens& t = kit::tokens();
    std::vector<const sw::Band*> hf, more;   // the HF bands are buttons, the rest are in a menu
    for (const auto& b : st().snap.sky.bands) (b.lowHz < 30e6 ? hf : more).push_back(&b);
    const int n = (int)hf.size() + (more.empty() ? 0 : 1);
    if (!n) return;
    const float sp = 3 * gUi, w = std::floor((ImGui::GetContentRegionAvail().x - sp * (n - 1)) / n);
    const float h = ImGui::GetTextLineHeight() * 2 + 10 * gUi;
    const double hz = dialHz(a);
    auto inBand = [hz](const sw::Band& b) { return hz >= b.lowHz && hz <= b.highHz; };
    auto color = [&t](const sw::Band& b) { return b.state == 2 ? t.ok : b.state == 1 ? t.warn : t.textDim; };
    auto word = [](const sw::Band& b) { return b.state == 2 ? tr("open") : b.state == 1 ? tr("marginal") : tr("closed"); };
    for (int i = 0; i < n; i++) {
        const sw::Band* b = i < (int)hf.size() ? hf[i] : nullptr;   // nullptr: More
        if (i) ImGui::SameLine(0, sp);
        const ImVec2 p = ImGui::GetCursorScreenPos(), p1(p.x + w, p.y + h);
        ImGui::PushID(i);
        const bool click = ImGui::InvisibleButton("##band", ImVec2(w, h));
        const bool here = b ? inBand(*b) : std::any_of(more.begin(), more.end(), [&](const sw::Band* m) { return inBand(*m); });
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p, p1, kit::u32(ImGui::IsItemHovered() || here ? t.bg3 : t.bg2), 3 * gUi);
        const char* name = b ? b->name.c_str() : tr("More");
        const ImVec2 ns = ImGui::CalcTextSize(name);
        dl->AddText(ImVec2(p.x + (w - ns.x) / 2, p.y + (b ? 3 * gUi : (h - ns.y) / 2)), kit::u32(t.text), name);
        if (b) {
            const ImVec2 ws = ImGui::CalcTextSize(word(*b));
            if (ws.x < w) dl->AddText(ImVec2(p.x + (w - ws.x) / 2, p.y + 5 * gUi + ns.y), kit::u32(color(*b)), word(*b));
            dl->AddRectFilled(ImVec2(p.x, p1.y - 3 * gUi), p1, kit::u32(color(*b)), 2 * gUi);
            if (click) tuneBand(a, *b);
        } else if (click) ImGui::OpenPopup("##morebands");
        if (here) dl->AddRect(p, p1, kit::u32(t.accent), 3 * gUi, 0, 2 * gUi);
        if (!b && ImGui::BeginPopup("##morebands")) {
            for (const sw::Band* m : more) {
                if (ImGui::Selectable(m->name.c_str(), inBand(*m), 0, ImVec2(70 * gUi, 0))) tuneBand(a, *m);
                ImGui::SameLine();
                ImGui::TextColored(color(*m), "%s", word(*m));
            }
            ImGui::EndPopup();
        }
        ImGui::PopID();
    }
}

// an address for another program, with a button that copies it
void programRow(const char* what, int port) {
    const std::string at = "127.0.0.1:" + std::to_string(port);
    ImGui::PushID(what);
    ImGui::AlignTextToFramePadding();
    if (ImGui::SmallButton(tr("Copy"))) ImGui::SetClipboardText(at.c_str());
    ImGui::SameLine();
    ImGui::Text("%s  %s", what, at.c_str());
    ImGui::PopID();
}

// where reception happens: one of the preset receivers, also served to other programs
void receiverRow(App& a) {
    const sw::Site* rx = site();
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", tr("Receiver"));
    ImGui::SameLine();
    ImGui::SetNextItemWidth(240 * gUi);
    if (ImGui::BeginCombo("##skysite", rx ? rx->name.c_str() : "-", ImGuiComboFlags_HeightLarge)) {
        for (const auto& x : st().snap.sites) if (ImGui::Selectable(x.name.c_str(), rx && rx->id == x.id)) setSite(x.id);
        ImGui::EndCombo();
    }
    const int rtl = rx ? rx->rtlPort : 0, iq = st().snap.iqPort;
    if (rtl || iq > 0) {
        ImGui::SameLine(0, 16 * gUi);
        if (ImGui::Button(tr("Use other programs"))) ImGui::OpenPopup("##skyprograms");
        if (ImGui::BeginPopup("##skyprograms")) {
            if (rtl) programRow("SDR++, rtl_tcp", rtl);
            if (iq > 0) programRow(tr("IQ (float, 48k)"), iq);
            ImGui::EndPopup();
        }
    }
    ImGui::SameLine(0, 16 * gUi);
    if (ImGui::Button(tr("Open in RX tab"))) openInRx(a);
}

void mainScreen(App& a) {
    header(a);
    messageRows(a);
    splitRow(a);
    receiverRow(a);
    bandRow(a);
    ImGui::Spacing();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float gap = 8 * gUi;
    const float leftW = std::clamp(avail.x * 0.23f, 280 * gUi, 330 * gUi);
    const float rightW = std::clamp(avail.x * 0.19f, 210 * gUi, 290 * gUi);
    ImGui::BeginChild("##skyleft", ImVec2(leftW, 0));
    static float satH = 0;   // as drawn last frame
    ImGui::BeginChild("##skystations", ImVec2(0, std::max(160 * gUi, ImGui::GetContentRegionAvail().y - satH)));
    stationsPanel(a);
    ImGui::EndChild();
    const float satY = ImGui::GetCursorPosY();
    satellitesPanel(a);
    satH = ImGui::GetCursorPosY() - satY + ImGui::GetStyle().ItemSpacing.y;
    ImGui::EndChild();
    ImGui::SameLine(0, gap);
    ImGui::BeginChild("##skymid", ImVec2(std::max(200 * gUi, avail.x - leftW - rightW - 2 * gap), 0), 0, ImGuiWindowFlags_NoScrollbar);
    const float h = ImGui::GetContentRegionAvail().y;
    // a short window: the map gives its height to the spectrum and waterfall (45 % down to 28 %)
    const float mapShare = std::clamp(0.28f + (h / gUi - 420) / 180 * 0.17f, 0.28f, 0.45f);
    ImGui::BeginChild("##skyspec", ImVec2(0, std::floor(h * (1 - mapShare))), 0, ImGuiWindowFlags_NoScrollbar);
    static float frac = 0.45f;
    spectrumWaterfall(a, frac, true, true);
    ImGui::EndChild();
    mapPanel(a, ImGui::GetContentRegionAvail());
    ImGui::EndChild();
    ImGui::SameLine(0, gap);
    ImGui::BeginChild("##skyright", ImVec2(0, 0));
    const bool tight = ImGui::GetContentRegionAvail().y < 520 * gUi;   // so that the chat stays on screen
    skyConditions(tight);
    txPanelBox(a, tight);
    if (!tight) ImGui::Spacing();
    ImGui::BeginChild("##skychat", ImVec2(0, std::max((tight ? 100 : 140) * gUi, ImGui::GetContentRegionAvail().y)));
    chatAndLog();
    ImGui::EndChild();
    ImGui::EndChild();
}

}  // namespace
}  // namespace skyui

void skyPanel(App& a) {
    using namespace skyui;
    load();
    State& s = st();
    static int lastFrame = -2;
    const bool entered = ImGui::GetFrameCount() > lastFrame + 1;
    lastFrame = ImGui::GetFrameCount();
    if (s.demo) fillDemo(a);
    else if (dect2::netgate::active()) { ImGui::TextDisabled("%s", tr("Skywave is off in incognito.")); return; }
    else if (!engineHere()) { ImGui::TextDisabled("%s", tr("This installation has no Skywave engine.")); return; }
    else if (s.online) {
        if (entered) restoreRadio(a);
        s.snap = sw::Client::instance().snapshot();
        follow(a);
    }
    if (!s.asked) {   // once per launch, when the tab is first opened
        ImGui::OpenPopup("##skyask");
        if (ImGui::BeginPopupModal("##skyask", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_AlwaysAutoResize)) {
            ImGui::TextUnformatted(tr("Connect to Skywave?"));
            ImGui::TextDisabled("%s", tr("Radio with other people over a simulated sky."));
            ImGui::Spacing();
            const ImVec2 sz(120 * gUi, 0);
            ImGui::PushID("ask");
            if (ImGui::Button(tr("Connect"), sz)) { s.asked = true; ImGui::CloseCurrentPopup(); connectSky(a); }
            ImGui::PopID();
            ImGui::SameLine();
            if (ImGui::Button(tr("Not now"), sz)) { s.asked = true; ImGui::CloseCurrentPopup(); }
            ImGui::EndPopup();
        }
        return;
    }
    if (!s.online) {
        if (!s.error.empty()) ImGui::TextColored(kit::tokens().error, "%s", tr(s.error.c_str()));
        if (ImGui::Button(tr("Connect"))) connectSky(a);
        return;
    }
    if (s.editStation) { setupScreen(); return; }
    generalTick(a);   // the receiver follows the demodulator and filter chosen here
    mainScreen(a);
}

void skyTick(App& a) {
    using namespace skyui;
    load();   // the radio list can start the Skywave radio without this tab: it needs the saved station
    if (currentView() != View::Sky && transmitting()) stopTx();   // never on air from a screen that does not show it
    splitCheck(a);
    txPump(a);
}
