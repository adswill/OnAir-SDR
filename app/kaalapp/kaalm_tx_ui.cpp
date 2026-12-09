// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the Transmit tab (drawKaalmTx): station, songs, one Start button, and everything else under More options. Plain English texts.
#include "app_state.h"
#include "file_dialog.h"
#include "kaalm_tx.h"
#include "picture_ui.h"
#include "playlist_source.h"
#include "slot_ui.h"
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
void drawVoiceData(AppState& s);   // ui.cpp
LiveAudioSource& liveInput();      // live_audio_ui.cpp
void drawLiveInput(AppState& s);
std::string liveInputDevice();

namespace {

struct Panel {
    KaalmTxSettings set;
    KaalmTxController ctl;
    PictureSet pics;
    std::shared_ptr<PlaylistSource> pl[2];   // the song lists of the run in progress (kept for Previous / Skip and the track display)
    std::string msg, saved;
    bool loaded = false;
    int src[2] = {0, 0};    // per slot: 0 File, 1 Live input
};

std::string path() { return configDir() + "/kaalm_tx.txt"; }

constexpr ImVec4 kWarn(1.f, 0.55f, 0.4f, 1.f);

bool inputStr(const char* label, std::string& v, size_t maxChars, float width) {
    char b[1100];
    snprintf(b, sizeof b, "%s", v.c_str());
    ImGui::SetNextItemWidth(width);
    if (!ImGui::InputText(label, b, std::min(sizeof b, maxChars + 1))) return false;
    v = b;
    return true;
}

std::string clock(double sec) {
    if (sec < 0) sec = 0;
    char b[32];
    snprintf(b, sizeof b, "%d:%02d", (int)sec / 60, (int)sec % 60);
    return b;
}

// the plain-words name of each quality choice; the technical numbers go to the tooltip
const char* qualityName(dect2::kaalm::ProfileId id) {
    using dect2::kaalm::ProfileId;
    switch (id) {
        case ProfileId::Layered2x24: return "Two stations, 24 kbit/s each (recommended)";
        case ProfileId::Strong2x32: return "Two stations, 22 kbit/s each (clearer signal)";
        case ProfileId::Stereo1x72: return "One station, high quality stereo 54 kbit/s";
        case ProfileId::Narrow1x32: return "One station, 22 kbit/s, 10 kHz";
        case ProfileId::Narrow1x16: return "One station, 11 kbit/s, 5 kHz narrow";
        case ProfileId::Audio1x12: return "One station, narrow: about 4 kHz";
        case ProfileId::Audio1x8: return "One station, narrow: 2.7 kHz (SSB)";
        case ProfileId::Audio1x6: return "One station, narrow: 2 kHz";
        case ProfileId::Audio1x4: return "One station, narrow: 1.5 kHz";
        case ProfileId::Audio1x2: return "One station, narrow: 1 kHz";
        default: return "One station, data only, fits a voice channel";
    }
}

void startMusic(AppState& s, Panel& P) {
    KaalmTxSettings& k = P.set;
    P.msg.clear();
    if (P.src[0] == 0 && s.settings.kaalmSlots[0].tracks.empty()) { P.msg = "Add some songs first."; return; }
    KaalmTxConfig c;
    c.profile = (dect2::kaalm::ProfileId)k.profile;
    const bool two = dect2::kaalm::profileById(c.profile).slots == 2 && k.slotB;
    for (int i = 0; i < 2 && P.msg.empty(); i++) {
        P.pl[i].reset();
        const SlotConfig sc = s.settings.kaalmSlots[i];
        c.slot[i].name = sc.serviceName;
        c.slot[i].callsign = sc.callsign;
        if (i == 1 && !two) continue;
        if (i == 0 && P.src[0] == 1) {
            LiveAudioSource& lv = liveInput();
            std::string err;
            if (!lv.capturing() && !s.mute && !lv.startCapture(liveInputDevice(), err)) { P.msg = "Live input: " + err; break; }
            c.slot[0].source = std::shared_ptr<IAudioSource>(&lv, [](IAudioSource*) {});   // the shared input outlives the run
            continue;
        }
        if (sc.tracks.empty()) continue;
        if (s.mute) { P.msg = "Sound is switched off (--mute)."; break; }
        auto pl = std::make_shared<PlaylistSource>(sc);
        pl->pull(nullptr, 0);   // opens the first track now: the name and the now-playing text start right
        P.pl[i] = pl;
        c.slot[i].source = pl;
        c.slot[i].nameFn = [pl, sc] { const PlaylistStatus st = pl->status(); return serviceNameFor(sc, st.cur.path, st.cur.title); };   // follows the song when 'Use the song title as the station name' is ticked
        if (i == 0 && k.titlesAsNowPlaying) c.nowPlayingFn = [pl] { const PlaylistStatus st = pl->status(); return nowPlayingFor(st.cur.path, st.cur.title); };
    }
    c.slotB = two;
    c.meta.stationName = P.pl[0] ? c.slot[0].nameFn() : c.slot[0].name;
    c.meta.callsign = c.slot[0].callsign;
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
    if (P.msg.empty()) P.ctl.setPictures(P.pics.jpegs());   // before the first segment is made
    if (!P.msg.empty() || !P.ctl.start(c, P.msg)) for (auto& p : P.pl) p.reset();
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
        for (int i = 0; i < 2; i++)   // a single file chosen before the song lists existed becomes a one-song list
            if (!k.slot[i].file.empty() && s.settings.kaalmSlots[i].tracks.empty()) { s.settings.kaalmSlots[i].tracks.push_back(k.slot[i].file); k.slot[i].file.clear(); }
    }
    const bool run = P.ctl.running();
    const auto& infos = kaalmProfileInfos();
    const auto& cur = infos[(size_t)k.profile];
    const bool twoProfile = dect2::kaalm::profileById(cur.id).slots == 2;
    auto live = [&](int i) { return run && P.pl[i]; };
    auto liveStatus = [&](int i) { PlaylistStatus st; if (live(i)) st = P.pl[i]->status(); return st; };
    for (int i = 0; i < 2; i++) {
        SlotConfig& sc = s.settings.kaalmSlots[i];
        if (live(i)) { const PlaylistStatus st = liveStatus(i); sc.nowPlaying = nowPlayingFor(st.cur.path, st.cur.title); } else sc.nowPlaying.clear();
    }

    // 1. Station
    ImGui::SeparatorText("Station");
    ImGui::BeginDisabled(run);
    drawStationFields(s.settings.kaalmSlots[0], 2);
    ImGui::EndDisabled();

    // 2. Songs
    ImGui::SeparatorText("Songs");
    ImGui::BeginDisabled(run);
    {
        const PlaylistStatus st = liveStatus(0);
        drawSongs(s.settings.kaalmSlots[0], 2, live(0) ? &st : nullptr, false, 5.f);
    }
    ImGui::Checkbox("Use song titles as the station's now-playing text", &k.titlesAsNowPlaying);
    ImGui::EndDisabled();

    // 3. Start / Stop and one status line
    ImGui::Spacing();
    if (!run) {
        ImGui::BeginDisabled(s.tx.running());
        if (ImGui::Button("Start broadcasting", ImVec2(240, 44))) startMusic(s, P);
        ImGui::EndDisabled();
    } else if (ImGui::Button("Stop", ImVec2(240, 44))) P.ctl.stop();
    ImGui::SameLine();
    ImGui::BeginGroup();
    if (P.msg.empty()) P.msg = P.ctl.lastError();
    if (run) {
        const PlaylistStatus st = liveStatus(0);
        if (live(0) && st.finished) ImGui::TextUnformatted("On air: the song list is finished");
        else if (live(0)) ImGui::Text("On air: %s - %s", st.cur.label.c_str(), clock(st.elapsed).c_str());
        else ImGui::TextUnformatted("On air");
        if (live(0)) {
            if (ImGui::SmallButton("Previous song")) P.pl[0]->previous();
            ImGui::SameLine(); if (ImGui::SmallButton("Next song")) P.pl[0]->skip();
        }
    } else if (!P.msg.empty()) ImGui::TextColored(kWarn, "%s", P.msg.c_str());
    else ImGui::TextUnformatted("Stopped");
    ImGui::EndGroup();

    // 4. Everything else
    ImGui::Spacing();
    if (s.expandAll) ImGui::SetNextItemOpen(true);
    if (ImGui::CollapsingHeader("More options")) {
        ImGui::BeginDisabled(run);
        bool liveOn = P.src[0] == 1;
        ImGui::SetNextItemWidth(430);
        if (ImGui::BeginCombo("Quality", qualityName(cur.id))) {
            for (size_t i = 0; i < infos.size(); i++) {
                ImGui::PushID((int)i);
                if (ImGui::Selectable(qualityName(infos[i].id), (int)i == k.profile)) k.profile = (int)i;
                ImGui::SameLine(); ImGui::TextDisabled("(%.0f kHz)", infos[i].bandwidthHz / 1000);
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine(); ImGui::TextDisabled("(%.1f kHz)", cur.bandwidthHz / 1000);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("The width of the signal. Needs about %.0f dB signal-to-noise.", cur.requiredSnrDb);
        if ((int)cur.id >= (int)dect2::kaalm::ProfileId::Audio1x12) ImGui::TextDisabled("%s", cur.note);
        ImGui::Checkbox("Send live sound instead of songs", &liveOn);
        P.src[0] = liveOn ? 1 : 0;
        if (liveOn) {
            ImGui::EndDisabled();   // the live input has its own Start and Stop and works while sending
            drawLiveInput(s);
            ImGui::BeginDisabled(run);
        }
        ImGui::Checkbox("Use the song title as the station name", &s.settings.kaalmSlots[0].useFileName);
        if (twoProfile) {
            ImGui::Checkbox("Add a second station", &k.slotB);
            if (k.slotB) {
                ImGui::Indent();
                drawStation(s.settings.kaalmSlots[1], 1, nullptr, 3.f);
                ImGui::Unindent();
            }
        }
        if (!k.titlesAsNowPlaying) inputStr("Now-playing text", k.nowPlaying, 64, 420);
        inputStr("Country (2 letters)", k.country, 2, 40);
        ImGui::SameLine(0, 24);
        inputStr("Language (2 letters)", k.language, 2, 40);
        {
            char b[1100];
            snprintf(b, sizeof b, "%s", k.bio.c_str());
            ImGui::TextUnformatted("About the station");
            ImGui::PushItemFlag(ImGuiItemFlags_AllowDuplicateId, true);   // the multiline box registers its id twice (frame and child)
            if (ImGui::InputTextMultiline("##txbio", b, 1001, ImVec2(420, 56))) k.bio = b;
            ImGui::PopItemFlag();
            if (k.bio.size() > kKaalmBioCarried)
                ImGui::TextColored(kWarn, "Only the first %zu of %zu characters are sent.", kKaalmBioCarried, k.bio.size());
        }
        ImGui::SetNextItemWidth(200);
        ImGui::SliderFloat("Level", &k.level, 0.05f, 1.f, "%.2f");
        ImGui::Checkbox("Save to a WAV file instead of sending", &k.toWav);
        if (k.toWav) {
            inputStr("WAV file", k.wavPath, 500, 420);
            ImGui::SetNextItemWidth(120);
            ImGui::InputInt("Seconds", &k.wavSeconds);
        }
        ImGui::EndDisabled();
        if (s.expandAll) ImGui::SetNextItemOpen(true);
        if (ImGui::TreeNode("Pictures")) {
            if (drawPictureEditor(P.pics, s.backend, 2000)) P.ctl.setPictures(P.pics.jpegs());   // takes effect at the next segment, also while sending
            ImGui::TreePop();
        }
        if (s.expandAll) ImGui::SetNextItemOpen(true);
        if (ImGui::TreeNode("Voice and data mode")) {
            drawVoiceData(s);
            ImGui::TreePop();
        }
    }
    k.sanitize();

    const std::string now = k.text();
    if (now != P.saved) {
        dect2::SaveStream(path()) << now;
        P.saved = now;
    }
}

}  // namespace kaalapp
