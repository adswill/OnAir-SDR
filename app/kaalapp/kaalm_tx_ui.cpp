// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the KAAL-M music transmit panel, drawn inside the Transmit tab (drawKaalmTx). Plain English texts.
#include "app_state.h"
#include "file_dialog.h"
#include "kaalm_tx.h"
#include "kaalm_tx_settings.h"
#include "live_audio_source.h"
#include "dect2/common/incognito.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>

namespace kaalapp {

void drawKaalmTx(AppState& s);
LiveAudioSource& liveInput();      // live_audio_ui.cpp
void drawLiveInput(AppState& s);
std::string liveInputDevice();

namespace {

struct Panel {
    KaalmTxSettings set;
    KaalmTxController ctl;
    std::string msg, saved;
    bool loaded = false;
    int src[2] = {0, 0};    // per slot: 0 File, 1 Live input
};

std::string path() { return configDir() + "/kaalm_tx.txt"; }

bool inputStr(const char* label, std::string& v, size_t maxChars, float width) {
    char b[1100];
    snprintf(b, sizeof b, "%s", v.c_str());
    ImGui::SetNextItemWidth(width);
    if (!ImGui::InputText(label, b, std::min(sizeof b, maxChars + 1))) return false;
    v = b;
    return true;
}

}  // namespace

void drawKaalmTx(AppState& s) {
    static Panel P;
    KaalmTxSettings& k = P.set;
    if (!P.loaded) {
        P.loaded = true;
        std::ifstream f(path());
        if (f) { std::ostringstream b; b << f.rdbuf(); k = KaalmTxSettings::parse(b.str()); }
        P.saved = k.text();
    }
    const bool run = P.ctl.running();
    const auto& infos = kaalmProfileInfos();
    const auto& cur = infos[(size_t)k.profile];
    ImGui::BeginDisabled(run);
    ImGui::SetNextItemWidth(360);
    if (ImGui::BeginCombo("Profile", cur.label)) {
        for (size_t i = 0; i < infos.size(); i++) {
            char l[200];
            snprintf(l, sizeof l, "%s  -  %.1f kHz, %.0f dB", infos[i].label, infos[i].bandwidthHz / 1000, infos[i].requiredSnrDb);
            if (ImGui::Selectable(l, (int)i == k.profile)) k.profile = (int)i;
        }
        ImGui::EndCombo();
    }
    ImGui::TextDisabled("Occupies %.2f kHz, needs about %.0f dB signal-to-noise (%s).", cur.bandwidthHz / 1000, cur.requiredSnrDb, cur.note);
    const int slots = dect2::kaalm::profileById(cur.id).slots;
    for (int i = 0; i < slots; i++) {
        ImGui::PushID(i);
        ImGui::Separator();
        if (i == 1) ImGui::Checkbox("Slot B on", &k.slotB);
        else ImGui::TextUnformatted("Slot A");
        if (i == 0 || k.slotB) {
            KaalmSlotSettings& sl = k.slot[i];
            if (i == 1 && P.src[0] == 1) P.src[1] = 0;   // one live input: slot A has it
            ImGui::SetNextItemWidth(160);
            if (ImGui::BeginCombo("Source", P.src[i] ? "Live input" : "File")) {
                if (ImGui::Selectable("File", P.src[i] == 0)) P.src[i] = 0;
                ImGui::BeginDisabled(i == 1 && P.src[0] == 1);
                if (ImGui::Selectable("Live input", P.src[i] == 1)) P.src[i] = 1;
                ImGui::EndDisabled();
                ImGui::EndCombo();
            }
            if (P.src[i] == 1) {
                ImGui::EndDisabled();   // the live widget has its own Start/Stop and works while transmitting
                drawLiveInput(s);
                ImGui::BeginDisabled(run);
            } else {
            if (ImGui::Button("Choose audio file...")) { const std::string f = pickAudioFile(); if (!f.empty()) sl.file = f; }
            ImGui::SameLine();
            const size_t cut = sl.file.find_last_of("/\\");
            ImGui::TextUnformatted(sl.file.empty() ? "no file chosen" : sl.file.substr(cut == std::string::npos ? 0 : cut + 1).c_str());
            inputStr("Path", sl.file, 500, 420);
            }
            inputStr("Station name", sl.name, 16, 200);
            ImGui::SameLine();
            inputStr("Callsign", sl.callsign, 12, 140);
        }
        ImGui::PopID();
    }
    ImGui::Separator();
    inputStr("Now playing", k.nowPlaying, 64, 420);
    inputStr("Country", k.country, 2, 40);
    ImGui::SameLine();
    inputStr("Language", k.language, 2, 40);
    {
        char b[1100];
        snprintf(b, sizeof b, "%s", k.bio.c_str());
        if (ImGui::InputTextMultiline("About the station", b, 1001, ImVec2(420, 56))) k.bio = b;
        if (k.bio.size() > kKaalmBioCarried)
            ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram), "Only the first %zu of %zu characters are sent.", kKaalmBioCarried, k.bio.size());
    }
    ImGui::Separator();
    ImGui::Checkbox("Save to a WAV file instead of SimTX", &k.toWav);
    if (k.toWav) {
        inputStr("WAV file", k.wavPath, 500, 420);
        ImGui::SetNextItemWidth(120);
        ImGui::InputInt("Seconds", &k.wavSeconds);
    }
    ImGui::SetNextItemWidth(200);
    ImGui::SliderFloat("Level (headroom)", &k.level, 0.05f, 1.f, "%.2f");
    ImGui::EndDisabled();
    k.sanitize();

    if (!run) {
        if (ImGui::Button("Start KAAL-M")) {
            P.msg.clear();
            KaalmTxConfig c;
            c.profile = (dect2::kaalm::ProfileId)k.profile;
            std::string err;
            for (int i = 0; i < 2 && P.msg.empty(); i++) {
                c.slot[i].name = k.slot[i].name;
                c.slot[i].callsign = k.slot[i].callsign;
                if (i == 1 && !k.slotB) continue;
                if (P.src[i] == 1) {
                    LiveAudioSource& lv = liveInput();
                    if (!lv.capturing() && !s.mute && !lv.startCapture(liveInputDevice(), err)) { P.msg = "live input: " + err; break; }
                    c.slot[i].source = std::shared_ptr<IAudioSource>(&lv, [](IAudioSource*) {});   // the shared input outlives the run
                    continue;
                }
                if (k.slot[i].file.empty()) continue;
                if (s.mute) { P.msg = "the audio files are off (--mute)"; break; }
                auto f = std::make_shared<FileAudioSource>();
                if (!f->open(k.slot[i].file, err)) { P.msg = "slot " + std::string(i ? "B: " : "A: ") + err; break; }
                c.slot[i].source = f;
            }
            c.slotB = k.slotB;
            c.meta.stationName = k.slot[0].name;
            c.meta.callsign = k.slot[0].callsign;
            c.meta.nowPlaying = k.nowPlaying;
            c.meta.bio = k.bioSent();
            c.meta.country = k.country;
            c.meta.language = k.language;
            c.level = k.level;
            c.toWav = k.toWav;
            c.wavPath = k.wavPath;
            c.seconds = k.toWav ? k.wavSeconds : 0;
            c.net = s.settings.link.net();
            c.sampleRateHz = s.settings.link.sampleRateHz;
            if (P.msg.empty()) P.ctl.start(c, P.msg);
        }
    } else if (ImGui::Button("Stop KAAL-M")) P.ctl.stop();
    ImGui::SameLine();
    ImGui::TextUnformatted(P.ctl.status().c_str());
    if (P.msg.empty()) P.msg = P.ctl.lastError();
    if (!P.msg.empty()) ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram), "%s", P.msg.c_str());
    ImGui::ProgressBar(std::min(1.f, P.ctl.peak()), ImVec2(240, 0), "level");
    ImGui::SameLine();
    ImGui::Text("%.1f s sent", P.ctl.seconds());
    if (run || P.ctl.cpuLoad() > 0)
        ImGui::TextDisabled("Encoder %.0f%% of real time (%.1fx faster), %llu underruns, %.2f kHz wide", P.ctl.cpuLoad() * 100, P.ctl.renderSpeed(),
                            (unsigned long long)P.ctl.underruns(), P.ctl.occupiedHz() / 1000);

    const std::string now = k.text();
    if (now != P.saved) {
        dect2::SaveStream(path()) << now;
        P.saved = now;
    }
}

}  // namespace kaalapp
