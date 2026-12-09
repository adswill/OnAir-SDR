// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the Transmit tab (drawKaalmTx): station, songs, one Start button, and everything else under More options. Plain English texts.
#include "app_state.h"
#include "file_dialog.h"
#include "guide_ui.h"
#include "kaalm_tx.h"
#include "perf_timers.h"
#include "picture_ui.h"
#include "playlist_source.h"
#include "slot_ui.h"
#include "kaalm_tx_settings.h"
#include "live_audio_source.h"
#include "dect2/common/incognito.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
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
int linkTestState();   // ui.cpp: 1 the SimTX link tab found SimTX, 2 it did not, 0 not tested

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

// The three things a person decides: 0 one station, best sound (72 kbit/s), 1 two stations (24 kbit/s each), 2 one station, narrow (32 or 16 kbit/s).
int modeOf(int profile) { return profile == 2 ? 0 : (profile == 0 || profile == 1) ? 1 : 2; }

// A profile the page does not offer (the 2 x 32 and the voice-channel ones) becomes the nearest offered one.
int offeredProfile(int profile) { return profile == 1 ? 0 : profile == 5 ? 3 : profile; }

// Set KAAL_TX_DEBUG=1 to print what Start really configures.
void debugPrint(const KaalmTxConfig& c, bool two, const KaalmTxSettings& k) {
    if (!getenv("KAAL_TX_DEBUG")) return;
    const auto& p = dect2::kaalm::profileById(c.profile);
    const auto b = dect2::kaalm::computeBudget(p);
    fprintf(stderr, "[kaal-tx] profile id=%d (%s) slots=%d layers=%d bandwidth=%.0f Hz level=%.2f two=%d (slotB setting %d)\n", (int)c.profile, p.name, p.slots, p.audioLayers, p.channelHz(), c.level, (int)two, (int)k.slotB);
    for (size_t i = 0; i < b.slots.size(); i++)
        fprintf(stderr, "[kaal-tx]   slot %zu: %zu bytes per superframe (%.1f kbit/s), source=%s name='%s' callsign='%s'\n", i, b.slots[i].infoBytes, b.slots[i].netKbps, c.slot[i].source ? "yes" : "silent", c.slot[i].name.c_str(), c.slot[i].callsign.c_str());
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
    if (P.src[0] == 0 && s.settings.kaalmSlots[0].tracks.empty()) { P.msg = "Add some songs to station A first."; return; }
    KaalmTxConfig c;
    c.profile = (dect2::kaalm::ProfileId)k.profile;
    const bool two = dect2::kaalm::profileById(c.profile).slots == 2;   // the two-station choice always sends both stations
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
        c.slot[i].guideFn = [pl] { return pl->guideSchedule(8); };
        c.slot[i].nameFn = [pl, sc] { const PlaylistStatus st = pl->status(); return serviceNameFor(sc, st.cur.path, st.cur.title); };   // follows the song when 'Use the song title as the station name' is ticked
        if (k.titlesAsNowPlaying) c.slot[i].nowPlayingFn = [pl] { const PlaylistStatus st = pl->status(); return nowPlayingFor(st.cur.path, st.cur.title); };
        if (i == 0) c.nowPlayingFn = c.slot[0].nowPlayingFn;
    }
    c.slotB = two;
    c.meta.stationName = c.slot[0].name;   // the station name stays the chosen one; only the service table name follows the song
    c.meta.callsign = c.slot[0].callsign;
    c.meta.nowPlaying = k.nowPlaying;
    c.meta.bio = k.bioSent();
    c.meta.country = k.country;
    c.meta.language = k.language;
    c.level = k.level;
    c.sendGuide = k.sendGuide;
    c.toWav = k.toWav;
    c.wavPath = k.wavPath;
    c.seconds = k.toWav ? k.wavSeconds : 0;
    c.net = s.settings.link.net();
    c.sampleRateHz = s.settings.link.sampleRateHz;
    debugPrint(c, two, k);
    if (P.msg.empty()) P.ctl.setPictures(P.pics.jpegs());   // before the first segment is made
    if (!P.msg.empty() || !P.ctl.start(c, P.msg)) for (auto& p : P.pl) p.reset();
}

}  // namespace

void drawKaalmTx(AppState& s) {
    KAAL_PERF("tx panel (all)");
    static Panel P;
    KaalmTxSettings& k = P.set;
    if (!P.loaded) {
        P.loaded = true;
        std::ifstream f(path());
        if (f) { std::ostringstream b; b << f.rdbuf(); k = KaalmTxSettings::parse(b.str()); }
        k.profile = offeredProfile(k.profile);
        P.saved = k.text();
        for (int i = 0; i < 2; i++)   // a single file chosen before the song lists existed becomes a one-song list
            if (!k.slot[i].file.empty() && s.settings.kaalmSlots[i].tracks.empty()) { s.settings.kaalmSlots[i].tracks.push_back(k.slot[i].file); k.slot[i].file.clear(); }
    }
    static bool perfStarted = false;
    if (!perfStarted && perf::on() && getenv("KAAL_PERF_TX")) { perfStarted = true; P.src[0] = 1; startMusic(s, P); }   // developer: KAAL_PERF=1 KAAL_PERF_TX=1 starts the broadcast (live input, silent with --mute) at once
    const bool run = P.ctl.running();
    if (run) s.live = true;   // the level meter, the song clock and the status move by themselves
    const auto& infos = kaalmProfileInfos();
    auto live = [&](int i) { return run && P.pl[i]; };
    auto liveStatus = [&](int i) { PlaylistStatus st; if (live(i)) st = P.pl[i]->status(); return st; };
    for (int i = 0; i < 2; i++) {
        SlotConfig& sc = s.settings.kaalmSlots[i];
        if (live(i)) { const PlaylistStatus st = liveStatus(i); sc.nowPlaying = nowPlayingFor(st.cur.path, st.cur.title); } else sc.nowPlaying.clear();
    }

    // A. What do you want to broadcast?
    ImGui::SeparatorText("What do you want to broadcast?");
    ImGui::BeginDisabled(run);
    int mode = modeOf(k.profile);
    const int oldMode = mode;
    const struct { const char* title; const char* desc; } kModes[3] = {
        {"One station, best sound", "72 kbit/s stereo, needs a strong signal"},
        {"Two stations", "24 kbit/s each, works on weaker signals"},
        {"One station, narrow", "fits a narrow channel"}};
    for (int m = 0; m < 3; m++) {
        ImGui::PushID(m);
        if (ImGui::RadioButton(kModes[m].title, mode == m)) mode = m;
        ImGui::SameLine(0, 12);
        ImGui::TextDisabled("%s", kModes[m].desc);
        if (m == 2 && mode == 2) {
            ImGui::SameLine(0, 24);
            const bool audioNarrow = k.profile >= 6;
            const bool n16 = k.profile == 4;
            if (ImGui::RadioButton("32 kbit/s", !n16 && !audioNarrow)) k.profile = 3;
            ImGui::SameLine();
            if (ImGui::RadioButton("16 kbit/s", n16)) k.profile = 4;
            ImGui::SameLine();
            if (ImGui::RadioButton("Narrower", audioNarrow)) k.profile = 6;
            if (audioNarrow) {
                static const char* kNarrowNames[] = {"about 4 kHz", "2.7 kHz (SSB)", "2 kHz", "1.5 kHz", "1 kHz"};
                ImGui::SameLine();
                ImGui::SetNextItemWidth(150);
                if (ImGui::BeginCombo("##narrowW", kNarrowNames[std::max(0, std::min(4, k.profile - 6))])) {
                    for (int n = 0; n < 5; n++)
                        if (ImGui::Selectable(kNarrowNames[n], k.profile == 6 + n)) k.profile = 6 + n;
                    ImGui::EndCombo();
                }
            }
        }
        ImGui::PopID();
    }
    if (mode != oldMode) k.profile = mode == 0 ? 2 : mode == 1 ? 0 : 3;
    if (mode == 1) k.slotB = true;
    ImGui::EndDisabled();
    {
        const auto& cur = infos[(size_t)k.profile];
        ImGui::TextDisabled("Occupies about %.1f kHz (needs about %.0f dB signal-to-noise)", cur.bandwidthHz / 1000, cur.requiredSnrDb);
        if (k.profile >= 6) ImGui::TextDisabled("%s", cur.note);
    }

    // B. The stations
    KAAL_PERF("tx B+C (stations..)");
    const bool two = mode == 1;
    ImGui::SeparatorText(two ? "Stations" : "Station");
    const float colW = two ? (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f : 0.f;
    const float boxH = ImGui::GetFrameHeightWithSpacing() * 8.2f;
    for (int i = 0; i < (two ? 2 : 1); i++) {
        if (i == 1) ImGui::SameLine();
        ImGui::BeginChild(i == 0 ? "stationA" : "stationB", ImVec2(colW, boxH));
        ImGui::BeginDisabled(run);
        drawStationFields(s.settings.kaalmSlots[i], 2 + i);
        if (i == 0) {
            bool liveOn = P.src[0] == 1;
            ImGui::Checkbox("Live input instead of songs", &liveOn);
            P.src[0] = liveOn ? 1 : 0;
        } else ImGui::Dummy(ImVec2(0, ImGui::GetFrameHeightWithSpacing() - ImGui::GetStyle().ItemSpacing.y));   // keeps the two song lists level
        if (i == 0 && P.src[0] == 1) {
            ImGui::EndDisabled();   // the live input has its own Start and Stop and works while sending
            drawLiveInput(s);
            ImGui::BeginDisabled(run);
        } else {
            const PlaylistStatus st = liveStatus(i);
            drawSongs(s.settings.kaalmSlots[i], 2 + i, live(i) ? &st : nullptr, false, 3.f);
        }
        ImGui::EndDisabled();
        ImGui::EndChild();
    }

    // C. Start / Stop, status, where it goes
    KAAL_PERF("tx C status");
    if (!run) {
        ImGui::BeginDisabled(s.tx.running());
        if (ImGui::Button("Start broadcasting", ImVec2(260, 46))) startMusic(s, P);
        ImGui::EndDisabled();
    } else if (ImGui::Button("Stop", ImVec2(260, 46))) P.ctl.stop();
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
            ImGui::SameLine();
        }
        if (k.toWav) ImGui::TextDisabled("Saving to a WAV file");
        else if (P.ctl.status().rfind("sending", 0) == 0) ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram), "Sending to SimTX: connected");
        else ImGui::TextColored(kWarn, "Sending to SimTX: not connected yet");
        if (P.ctl.peak() >= 0.999f) ImGui::TextColored(kWarn, "The signal is clipping: lower Level under Extras.");
    } else if (!P.msg.empty()) ImGui::TextColored(kWarn, "%s", P.msg.c_str());
    else ImGui::TextUnformatted("Stopped");
    ImGui::EndGroup();
    if (k.toWav) ImGui::TextDisabled("Output: a WAV file (set under Extras), nothing is sent to SimTX.");
    else {
        const LinkConfig& l = s.settings.link;
        ImGui::TextDisabled("Sends to SimTX at %s port %d, %.0f Hz. The radio frequency is set in SimTX.", l.host.c_str(), l.port, l.sampleRateHz);
        ImGui::SameLine();
        if (ImGui::SmallButton("SimTX link tab")) s.startTab = 1;
        if (!run && linkTestState() != 1) ImGui::TextColored(kWarn, "SimTX is not connected (start it, then press Test connection on the SimTX link tab). You can still press Start.");
    }

    // Extras
    ImGui::Spacing();
    KAAL_PERF("tx extras+save");
    if (s.expandAll) ImGui::SetNextItemOpen(true);
    if (ImGui::CollapsingHeader("Extras")) {
        ImGui::BeginDisabled(run);
        ImGui::SetNextItemWidth(200);
        ImGui::SliderFloat("Level", &k.level, 0.05f, 1.f, "%.2f");
        ImGui::SameLine(0, 24);
        ImGui::Checkbox("Station name follows the song title", &s.settings.kaalmSlots[0].useFileName);
        ImGui::Checkbox("Save to a WAV file instead of sending", &k.toWav);
        if (k.toWav) {
            inputStr("WAV file", k.wavPath, 500, 420);
            ImGui::SetNextItemWidth(120);
            ImGui::InputInt("Seconds", &k.wavSeconds);
        }
        drawGuideOptions(k.sendGuide);
        ImGui::Checkbox("Use song titles as the station's now-playing text", &k.titlesAsNowPlaying);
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
        ImGui::EndDisabled();
        if (s.expandAll) ImGui::SetNextItemOpen(true);
        if (ImGui::TreeNode("Pictures")) {
            if (drawPictureEditor(P.pics, s.backend, 2000)) P.ctl.setPictures(P.pics.jpegs());   // takes effect at the next segment, also while sending
            ImGui::TreePop();
        }
        if (s.expandAll) ImGui::SetNextItemOpen(true);
        if (ImGui::TreeNode("Sweep ID and voice and data mode")) {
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
