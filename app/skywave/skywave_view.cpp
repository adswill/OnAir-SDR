// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The view itself: the station set-up, then one screen with the frequency, bands, stations, spectrum, map and transmit.
#include "dect2/net/netgate.h"
#include "skywave_internal.h"
#include "../adsb/adsb_map.h"
#include "../general/general_panels.h"
#include "../ui/kit/theme_tokens.h"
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

void setupScreen(App& a) {
    State& s = st();
    const float formW = std::min(320 * gUi, ImGui::GetContentRegionAvail().x * 0.42f);
    ImGui::BeginChild("##skyform", ImVec2(formW, 0));
    ImGui::SeparatorText(tr("Your station"));
    auto label = [](const char* t) { ImGui::TextDisabled("%s", t); ImGui::SetNextItemWidth(-1); };
    label(tr("Callsign"));
    if (ImGui::InputText("##call", s.call, sizeof s.call, ImGuiInputTextFlags_CharsUppercase)) s.setup.callsign = s.call;
    label(tr("Grid square (or click the map)"));
    if (ImGui::InputText("##grid", s.grid, sizeof s.grid)) s.setup.grid = s.grid;
    const bool placed = dect2::fromMaidenhead(s.setup.grid, s.setup.lat, s.setup.lon);
    const char* antIds[] = {"dipole", "vertical", "yagi3", "longwire"};
    const char* ants[] = {tr("Half-wave dipole"), tr("Vertical"), tr("3-element Yagi"), tr("Long wire")};
    const char* noiseIds[] = {"city", "residential", "rural", "quiet"};
    const char* noises[] = {tr("City"), tr("Residential"), tr("Rural"), tr("Very quiet")};
    auto pick = [&](const char* id, std::string& value, const char* const* ids, const char* const* names) {
        int i = 0;
        for (int k = 0; k < 4; k++) if (value == ids[k]) i = k;
        if (ImGui::Combo(id, &i, names, 4)) value = ids[i];
    };
    label(tr("Antenna")); pick("##ant", s.setup.antenna, antIds, ants);
    label(tr("Local noise")); pick("##noise", s.setup.noise, noiseIds, noises);
    if (ImGui::TreeNode(trw("Advanced"))) {
        float h = (float)s.setup.antennaHeightM, az = (float)s.setup.antennaAzimuthDeg;
        label(tr("Antenna height")); if (ImGui::SliderFloat("##h", &h, 2, 40, "%.0f m")) s.setup.antennaHeightM = h;
        label(tr("Antenna direction")); if (ImGui::SliderFloat("##az", &az, 0, 359, "%.0f deg")) s.setup.antennaAzimuthDeg = az;
        ImGui::TreePop();
    }
    ImGui::Spacing();
    const bool engine = engineHere();
    const bool hidden = dect2::netgate::active();
    const bool ready = engine && !hidden && placed && !s.setup.callsign.empty();
    ImGui::BeginDisabled(!ready);
    ImGui::PushStyleColor(ImGuiCol_Button, kit::tokens().accent);
    ImGui::PushStyleColor(ImGuiCol_Text, kit::tokens().bg0);
    const char* go = s.online ? tr("Save") : tr("Go on air");
    if (ImGui::Button(go, ImVec2(-1, ImGui::GetFrameHeight() * 1.8f))) {
        if (s.online) { save(); if (!s.demo) sw::Client::instance().configure(s.setup); s.editStation = false; }
        else goOnAir(a);
    }
    ImGui::PopStyleColor(2);
    ImGui::EndDisabled();
    if (hidden) ImGui::TextDisabled("%s", tr("Skywave is off in incognito."));
    else if (!engine) ImGui::TextDisabled("%s", tr("This installation has no Skywave engine."));
    else if (!s.error.empty()) ImGui::TextColored(kit::tokens().error, "%s", tr(s.error.c_str()));
    ImGui::EndChild();
    ImGui::SameLine(0, 12 * gUi);
    static adsbmap::View view;
    static bool framed = false;
    if (!framed) { view.zoom = 2; view.lat = placed ? s.setup.lat : 30; view.lon = placed ? s.setup.lon : 15; framed = true; }
    const ImVec2 size = ImGui::GetContentRegionAvail(), p0 = ImGui::GetCursorScreenPos();
    adsbmap::draw(view, size);
    if (ImVec2 c; adsbmap::clickedAt(c)) {
        adsbmap::unproject(c, s.setup.lat, s.setup.lon);
        s.setup.grid = dect2::toMaidenhead(s.setup.lat, s.setup.lon, 6);
        snprintf(s.grid, sizeof s.grid, "%s", s.setup.grid.c_str());
    }
    if (placed) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->PushClipRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), true);
        dl->AddCircleFilled(adsbmap::project(s.setup.lat, s.setup.lon), 6 * gUi, kit::u32(kit::tokens().warn));
        dl->PopClipRect();
    }
}

// frequency, demodulator, S-meter, link
void header(App& a) {
    State& s = st();
    const kit::Tokens& t = kit::tokens();
    const float y = ImGui::GetCursorPosY(), line = ImGui::GetFrameHeight();
    char b[48];
    const long hz = std::lround(dialHz(a));
    snprintf(b, sizeof b, "%ld.%03ld.%02ld", hz / 1000000, hz / 1000 % 1000, hz % 1000 / 10);
    ImGui::SetWindowFontScale(2.4f);
    ImGui::TextUnformatted(b);
    ImGui::SetWindowFontScale(1.f);
    ImGui::SameLine(0, 6 * gUi);
    const float rowY = y + line * 0.5f;
    ImGui::SetCursorPosY(rowY); ImGui::TextDisabled("MHz");
    const int demods[] = {dect2::GenUsb, dect2::GenLsb, dect2::GenAm, dect2::GenCw};
    const char* names[] = {"USB", "LSB", "AM", "CW"};
    for (int i = 0; i < 4; i++) {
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
    if (!up && !s.snap.reason.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", s.snap.reason.c_str());
    ImGui::SameLine(); ImGui::SetCursorPosY(rowY);
    if (ImGui::Button(tr("Station"))) s.editStation = true;
    ImGui::SetCursorPosY(y + line * 2.2f);
    ImGui::Dummy(ImVec2(0, 0));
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

void bandRow(App& a) {
    const kit::Tokens& t = kit::tokens();
    const auto& bands = st().snap.sky.bands;
    if (bands.empty()) return;
    const float sp = 3 * gUi, w = std::floor((ImGui::GetContentRegionAvail().x - sp * (bands.size() - 1)) / bands.size());
    const float h = ImGui::GetTextLineHeight() * 2 + 10 * gUi;
    const double hz = dialHz(a);
    for (size_t i = 0; i < bands.size(); i++) {
        const sw::Band& b = bands[i];
        if (i) ImGui::SameLine(0, sp);
        const ImVec2 p = ImGui::GetCursorScreenPos(), p1(p.x + w, p.y + h);
        ImGui::PushID((int)i);
        if (ImGui::InvisibleButton("##band", ImVec2(w, h))) {
            tune(a, std::floor((b.lowHz + b.highHz) / 2000) * 1000, b.lowHz < 10e6 ? "lsb" : "usb");
        }
        const bool here = hz >= b.lowHz && hz <= b.highHz;
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p, p1, kit::u32(ImGui::IsItemHovered() || here ? t.bg3 : t.bg2), 3 * gUi);
        const ImVec4 c = b.state == 2 ? t.ok : b.state == 1 ? t.warn : t.textDim;
        const char* word = b.state == 2 ? tr("open") : b.state == 1 ? tr("marginal") : tr("closed");
        const ImVec2 n = ImGui::CalcTextSize(b.name.c_str()), ws = ImGui::CalcTextSize(word);
        dl->AddText(ImVec2(p.x + (w - n.x) / 2, p.y + 3 * gUi), kit::u32(t.text), b.name.c_str());
        if (ws.x < w) dl->AddText(ImVec2(p.x + (w - ws.x) / 2, p.y + 5 * gUi + n.y), kit::u32(c), word);
        dl->AddRectFilled(ImVec2(p.x, p1.y - 3 * gUi), p1, kit::u32(c), 2 * gUi);
        if (here) dl->AddRect(p, p1, kit::u32(t.accent), 3 * gUi, 0, 2 * gUi);
        ImGui::PopID();
    }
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
    if (rx && rx->rtlPort) {
        ImGui::SameLine(0, 16 * gUi);
        ImGui::TextDisabled("SDR++: rtl_tcp 127.0.0.1:%d", rx->rtlPort);
    }
    ImGui::SameLine(0, 16 * gUi);
    if (ImGui::Button(tr("Open in RX tab"))) openInRx(a);
}

void mainScreen(App& a) {
    header(a);
    splitRow(a);
    receiverRow(a);
    bandRow(a);
    ImGui::Spacing();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float gap = 8 * gUi;
    const float leftW = std::clamp(avail.x * 0.23f, 230 * gUi, 330 * gUi);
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
    ImGui::BeginChild("##skyspec", ImVec2(0, std::floor(h * 0.55f)), 0, ImGuiWindowFlags_NoScrollbar);
    static float frac = 0.45f;
    spectrumWaterfall(a, frac, true);
    ImGui::EndChild();
    mapPanel(a, ImGui::GetContentRegionAvail());
    ImGui::EndChild();
    ImGui::SameLine(0, gap);
    ImGui::BeginChild("##skyright", ImVec2(0, 0));
    skyConditions();
    txPanelBox(a);
    ImGui::Spacing();
    ImGui::BeginChild("##skychat", ImVec2(0, std::max(140 * gUi, ImGui::GetContentRegionAvail().y)));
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
    if (s.demo) fillDemo(a);
    else if (s.online) s.snap = sw::Client::instance().snapshot();
    if (!s.asked) {   // once per launch, when the tab is first opened
        ImGui::OpenPopup("##skyask");
        if (ImGui::BeginPopupModal("##skyask", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_AlwaysAutoResize)) {
            ImGui::TextUnformatted(tr("Connect to Skywave?"));
            ImGui::Spacing();
            const ImVec2 sz(120 * gUi, 0);
            if (ImGui::Button(tr("Connect"), sz)) { s.asked = true; ImGui::CloseCurrentPopup(); }
            ImGui::SameLine();
            if (ImGui::Button(tr("Not now"), sz)) { s.asked = s.declined = true; ImGui::CloseCurrentPopup(); }
            ImGui::EndPopup();
        }
        return;
    }
    if (s.declined) {
        ImGui::TextDisabled("%s", tr("You need to connect to use Skywave."));
        ImGui::PushID("again");
        if (ImGui::Button(tr("Connect"))) s.declined = false;
        ImGui::PopID();
        return;
    }
    if (!s.online || s.editStation) { setupScreen(a); return; }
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
