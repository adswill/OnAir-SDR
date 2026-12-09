// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the live input widget (drawLiveInput), drawn inside the KAAL-M panel when a slot's source is "Live input". Plain English texts.
#include "app_state.h"
#include "live_audio_source.h"
#include "dect2/audio/audioin.h"
#include "dect2/common/incognito.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace kaalapp {

LiveAudioSource& liveInput();
void drawLiveInput(AppState& s);

namespace {
struct LiveUi {
    LiveSettings set;
    LiveAudioSource src;
    std::vector<dect2::AudioInputDevice> devs;
    std::string msg, saved;
    bool loaded = false;
};
LiveUi& U() { static LiveUi u; return u; }
std::string path() { return configDir() + "/kaalm_live.txt"; }
}  // namespace

LiveAudioSource& liveInput() { return U().src; }
std::string liveInputDevice() { return U().set.device; }

void drawLiveInput(AppState& s) {
    LiveUi& u = U();
    LiveSettings& k = u.set;
    LiveAudioSource& src = u.src;
    if (!u.loaded) {
        u.loaded = true;
        std::ifstream f(path());
        if (f) { std::ostringstream b; b << f.rdbuf(); k = LiveSettings::parse(b.str()); }
        u.saved = k.text();
        if (!s.mute) u.devs = dect2::listAudioInputs();   // the list needs no microphone permission; nothing is opened here
    }
    const bool on = src.capturing();
    ImGui::BeginDisabled(on);
    std::string cur = "Default input";
    for (const auto& d : u.devs) if (d.id == k.device && !d.name.empty()) cur = d.name;
    ImGui::SetNextItemWidth(320);
    if (ImGui::BeginCombo("Input device", cur.c_str())) {
        if (ImGui::Selectable("Default input", k.device.empty())) k.device.clear();
        for (const auto& d : u.devs) {
            if (d.id.empty()) continue;
            if (ImGui::Selectable(d.name.c_str(), d.id == k.device)) k.device = d.id;
        }
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    if (ImGui::Button("Refresh") && !s.mute) u.devs = dect2::listAudioInputs();
    ImGui::EndDisabled();

    ImGui::SetNextItemWidth(220);
    ImGui::SliderFloat("Gain (dB)", &k.gainDb, -20.f, 20.f, "%+.1f");
    ImGui::SameLine();
    ImGui::Checkbox("Stereo", &k.stereo);
    ImGui::SameLine();
    ImGui::Checkbox("Monitor", &k.monitor);
    ImGui::Checkbox("Noise gate", &k.gate);
    if (k.gate) {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160);
        ImGui::SliderFloat("Threshold (dBFS)", &k.gateDb, -80.f, -10.f, "%.0f");
    }
    k.sanitize();
    src.setGainDb(k.gainDb);
    src.setStereo(k.stereo);
    src.setMonitor(k.monitor);
    src.setGate(k.gate, k.gateDb);

    if (!on) {
        if (ImGui::Button("Start live")) {
            u.msg.clear();
            if (s.mute) u.msg = "the audio input is off (--mute)";
            else src.startCapture(k.device, u.msg);
            src.resetCounters();
        }
    } else if (ImGui::Button("Stop live")) src.stopCapture();

    const LiveLevel lv = src.level();
    char t[64];
    snprintf(t, sizeof t, "peak %.0f dBFS, rms %.0f dBFS", lv.peakDb, lv.rmsDb);
    ImGui::ProgressBar(std::max(0.f, std::min(1.f, (lv.peakDb + 60.f) / 60.f)), ImVec2(260, 0), t);
    ImGui::SameLine();
    if (lv.clip) {
        ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram), "CLIP");
        if (ImGui::IsItemClicked()) src.clearClip();
    } else ImGui::TextDisabled("no clip");
    ImGui::TextDisabled("Delay from input to air about %.1f s (the transmit chain buffers superframes of 2.4 s), %llu underruns, %llu dropped frames.",
                        src.liveDelaySeconds(), (unsigned long long)src.underruns(), (unsigned long long)src.overruns());
    if (!u.msg.empty()) ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram), "%s", u.msg.c_str());

    const std::string now = k.text();
    if (now != u.saved) {
        dect2::SaveStream(path()) << now;
        u.saved = now;
    }
}

}  // namespace kaalapp
