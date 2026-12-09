// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the panels. Plain English texts, no translations (this program is not part of the main app's catalogues). The KAAL transmit
// choices are the ones of the main app's KAAL panel (app/kaal/kaal_ui.cpp).
#include "ui.h"
#include "file_dialog.h"
#include "rx_panel.h"
#include "slot_ui.h"
#include "dect2/audio/audioin.h"
#include "dect2/common/incognito.h"
#include "net/tcp_client.h"
#include "imgui.h"
#include <algorithm>
#include <atomic>
#include <thread>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace kaalapp {

void drawKaalmTx(AppState& s);   // kaalm_tx_ui.cpp

namespace {

std::string settingsPath() { return configDir() + "/settings.txt"; }

// InputText on a std::string with a character limit
bool inputStr(const char* label, std::string& v, size_t maxChars, float width, ImGuiInputTextFlags flags = 0) {
    char b[600];
    snprintf(b, sizeof b, "%s", v.c_str());
    ImGui::SetNextItemWidth(width);
    if (!ImGui::InputText(label, b, std::min(sizeof b, maxChars + 1), flags)) return false;
    v = b;
    return true;
}

}  // namespace

// Voice and data mode: the original transmit controls, shown under More options of the Transmit tab.
void drawVoiceData(AppState& s) {
    TxSettings& t = s.settings.tx;
    const bool run = s.tx.running();
    ImGui::TextDisabled("Leave the callsign and grid empty to send a demo name.");
    ImGui::Spacing();
    ImGui::BeginDisabled(run);
    static const char* const kFrames[2] = {"One voice stream (10 / 20 kHz)", "v4: four channels, voice and data, 20 kHz"};
    int fv = t.frame == 4 ? 1 : 0;
    ImGui::SetNextItemWidth(330);
    if (ImGui::Combo("Type", &fv, kFrames, 2)) t.frame = fv ? 4 : 3;
    if (t.frame == 4) {
        static const char* const kProf[4] = {"8.0 kbit/s per channel", "6.0 kbit/s per channel (default)", "4.8 kbit/s per channel (weak signals)", "3.2 kbit/s per channel (most robust)"};
        int pi = t.v4Profile - 1;
        ImGui::SetNextItemWidth(330);
        if (ImGui::Combo("Quality", &pi, kProf, 4)) t.v4Profile = pi + 1;
        ImGui::SetNextItemWidth(120);
        ImGui::SliderInt("Voice channels", &t.v4Voice, 0, 4);
        ImGui::Checkbox("Slower, more robust data", &t.v4Robust);
    } else {
        static const int kRates[4] = {12, 16, 24, 32};
        static const char* const kNames[4] = {"12 kbit/s (most robust)", "16 kbit/s", "24 kbit/s (20 kHz wide)", "32 kbit/s (20 kHz wide)"};
        int cur = 1;
        for (int i = 0; i < 4; i++) if (kRates[i] == t.bitrate) cur = i;
        ImGui::SetNextItemWidth(330);
        if (ImGui::BeginCombo("Voice quality", kNames[cur])) {
            for (int i = 0; i < 4; i++) if (ImGui::Selectable(kNames[i], i == cur)) t.bitrate = kRates[i];
            ImGui::EndCombo();
        }
    }
    ImGui::Separator();
    ImGui::Checkbox("Send the station name", &t.beacon);
    ImGui::BeginDisabled(!t.beacon);
    inputStr("Callsign (9 characters at most)", t.callsign, 9, 160, ImGuiInputTextFlags_CharsUppercase);
    inputStr("Grid (6 characters, e.g. KO26ab)", t.grid, 6, 120);
    ImGui::SetNextItemWidth(140); ImGui::InputDouble("Latitude (north +)", &t.lat, 0.0, 0.0, "%.5f");
    ImGui::SetNextItemWidth(140); ImGui::InputDouble("Longitude (east +)", &t.lon, 0.0, 0.0, "%.5f");
    ImGui::SetNextItemWidth(140); ImGui::InputDouble("Power (dBm, -40 to 87.5)", &t.powerDbm, 0.5, 5.0, "%.1f");
    inputStr("Bio text (100 characters at most)", t.text, 100, 420);
    ImGui::EndDisabled();
    ImGui::Separator();
    static const char* const kSrc[4] = {"Microphone", "Audio file", "Test tone", "Silence"};
    ImGui::SetNextItemWidth(260);
    ImGui::Combo("Audio", &t.audioSrc, kSrc, 4);
    if (t.audioSrc == 0) {
        static std::vector<dect2::AudioInputDevice> devs;
        if (devs.empty()) devs = dect2::listAudioInputs();
        std::string cur = "Default input";
        for (auto& d : devs) if (d.id == t.audioDevice && !d.id.empty()) cur = d.name;
        ImGui::SetNextItemWidth(330);
        if (ImGui::BeginCombo("Input device", cur.c_str())) {
            for (auto& d : devs) if (ImGui::Selectable(d.id.empty() ? "Default input" : d.name.c_str(), d.id == t.audioDevice)) t.audioDevice = d.id;
            ImGui::EndCombo();
        }
        ImGui::SetNextItemWidth(200); ImGui::SliderFloat("Mic gain", &t.micGain, 0.f, 4.f, "%.2f");
    } else if (t.audioSrc == 1) {
        if (ImGui::Button("Choose file...")) {
            const std::string p = pickAudioFile();
            if (!p.empty()) t.audioFile = p;
        }
        ImGui::SameLine();
        const size_t cut = t.audioFile.find_last_of("/\\");
        ImGui::TextUnformatted(t.audioFile.empty() ? "no file chosen" : t.audioFile.substr(cut == std::string::npos ? 0 : cut + 1).c_str());
        inputStr("Path", t.audioFile, 500, 420);   // the typed path stays editable (and is the only way on a platform without a file panel)
        ImGui::TextDisabled("The song list below plays instead of this single file when it has songs.");
        drawSlotEditor(s);
    } else if (t.audioSrc == 2) {
        ImGui::SetNextItemWidth(140); ImGui::InputDouble("Tone (Hz)", &t.toneHz, 10, 100, "%.0f");
    }
    ImGui::SetNextItemWidth(200); ImGui::SliderFloat("Output level", &t.level, 0.f, 1.f, "%.2f");
    ImGui::EndDisabled();
    s.settings.sanitize();
    drawSlotTransport(s);

    ImGui::Separator();
    if (!run) {
        if (ImGui::Button("Start")) {
            s.message.clear();
            if (s.mute && t.audioSrc == 0) s.message = "the microphone is off (--mute): pick a file, tone or silence";
            else s.tx.start(s.settings, s.message);
        }
    } else if (ImGui::Button("Stop")) s.tx.stop();
    ImGui::SameLine();
    ImGui::TextUnformatted(s.tx.status().c_str());
    if (!s.message.empty()) ImGui::TextColored(ImVec4(1.f, 0.55f, 0.4f, 1.f), "%s", s.message.c_str());
    ImGui::ProgressBar(std::min(1.f, s.tx.peak() * 1.5f), ImVec2(320, 0), "level");
    ImGui::SameLine();
    ImGui::Text("%.1f s sent", s.tx.seconds());
}

namespace {

std::string testMsg;
bool testOk = false;

void linkTab(AppState& s) {
    LinkConfig& l = s.settings.link;
    ImGui::SeparatorText("Connection");
    ImGui::BeginDisabled(s.tx.running());
    inputStr("Host", l.host, 120, 260);
    ImGui::SetNextItemWidth(120); ImGui::InputInt("Port", &l.port, 0, 0);
    ImGui::Checkbox("Match to signal (music page)", &l.matchSignal);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("The music page picks the smallest usual rate (48000, 96000, 192000, 384000, 768000, 1000000 Hz) that carries the chosen signal and shows it. Set SimTX's Bandwidth to the number shown. Untick to use the rate below.");
    ImGui::SetNextItemWidth(160); ImGui::InputDouble("Link sample rate (Hz)", &l.sampleRateHz, 0, 0, "%.0f");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("The sample rate of the signal sent to the transmitter program. A wide signal needs a faster link: 96000 carries about 86 kHz, 192000 about 173 kHz. The transmitter program must be set to the same rate.");
    ImGui::EndDisabled();
    if (ImGui::SmallButton("48000")) l.sampleRateHz = 48000;
    ImGui::SameLine(); if (ImGui::SmallButton("96000")) l.sampleRateHz = 96000;
    ImGui::SameLine(); if (ImGui::SmallButton("192000")) l.sampleRateHz = 192000;
    ImGui::SameLine(); if (ImGui::SmallButton("250000")) l.sampleRateHz = 250000;
    ImGui::SameLine(); if (ImGui::SmallButton("1000000")) l.sampleRateHz = 1e6;
    ImGui::Spacing();
    ImGui::BeginDisabled(s.tx.running());
    static std::atomic<int> testState{0};   // 0 idle, 1 connecting, 2 connected, 3 not connected: the connect (up to 3 s) never runs on the window thread
    if (const int st = testState.load(); st >= 2) { testOk = st == 2; testMsg = testOk ? "Connected" : "Not connected"; testState = 0; }
    if (testState.load() == 1) { testMsg = "Testing..."; testOk = false; }
    if (ImGui::Button("Test connection") && testState.load() == 0) {
        testState = 1;
        std::thread([host = l.host, port = l.port] {
            std::string err;
            const dect2::sock_t c = dect2::tcpConnect(host, port, 3000, err);
            const bool ok = c != dect2::kBadSock;
            if (ok) dect2::sockClose(c);
            testState = ok ? 2 : 3;
        }).detach();
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Start the transmitter program first, then check that this program can reach it.");
    ImGui::SameLine();
    if (const std::string p = l.problem(); !p.empty()) ImGui::TextColored(ImVec4(1.f, 0.55f, 0.4f, 1.f), "%s", p.c_str());
    else if (s.tx.running()) ImGui::Text("%s", s.tx.status().c_str());
    else if (!testMsg.empty()) ImGui::TextColored(testOk ? ImVec4(0.4f, 0.9f, 0.5f, 1.f) : ImVec4(1.f, 0.55f, 0.4f, 1.f), "%s", testMsg.c_str());
    else ImGui::TextDisabled("Not tested");
}

void settingsTab(AppState& s) {
    ImGui::SetNextItemWidth(200);
    ImGui::SliderInt("Text size (%)", &s.settings.uiScalePercent, 75, 200);
    if (s.expandAll) ImGui::SetNextItemOpen(true);
    if (ImGui::CollapsingHeader("Advanced")) ImGui::TextDisabled("Settings file: %s", settingsPath().c_str());
}

}  // namespace

int linkTestState() { return testMsg.empty() ? 0 : testOk ? 1 : 2; }

void loadSettings(AppState& s) {
    std::ifstream f(settingsPath());
    std::stringstream b;
    b << f.rdbuf();
    s.settings = Settings::parse(b.str());
}

void drawUi(AppState& s) {
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->Pos);
    ImGui::SetNextWindowSize(vp->Size);
    ImGui::Begin("onair-kaal", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);
    if (s.tx.running()) s.live = true;
    auto sel = [&](int i) { return s.startTab == i ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None; };
    if (ImGui::BeginTabBar("tabs")) {
        if (ImGui::BeginTabItem("Transmit", nullptr, sel(0))) { drawKaalmTx(s); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("SimTX link", nullptr, sel(1))) { linkTab(s); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Receive", nullptr, sel(2))) { drawRxPanel(s); ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Settings", nullptr, sel(3))) { settingsTab(s); ImGui::EndTabItem(); }
        ImGui::EndTabBar();
    }
    s.startTab = -1;   // the tab asked for at the start is selected once
    ImGui::End();
    s.settings.sanitize();
    static std::string saved;
    const std::string now = s.settings.text();
    if (now != saved) {   // save when something changed (the first frame writes the loaded settings back, which is harmless)
        if (!saved.empty()) {
            std::error_code ec;
            std::filesystem::create_directories(configDir(), ec);
            dect2::SaveStream(settingsPath()) << now;
        }
        saved = now;
    }
}

}  // namespace kaalapp
