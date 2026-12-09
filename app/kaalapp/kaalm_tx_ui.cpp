// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the Transmit tab (drawKaalmTx): a flat list of every profile, Start / Stop, the stations and the options, all visible. Plain English texts.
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
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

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

// A profile the list does not know (an old saved number) becomes the first listed one.
int offeredProfile(int profile) {
    for (dect2::kaalm::ProfileId id : dect2::kaalm::allProfiles()) if ((int)id == profile) return profile;
    return dect2::kaalm::allProfiles().empty() ? 0 : (int)dect2::kaalm::allProfiles().front();
}

// One line of the profile list: a group header or a profile. Width and net rate come from the core profile table, the needed
// signal-to-noise from the app's table (kaalmProfileInfos); a profile without a needed value shows "-".
struct ProfileRow {
    bool header = false;
    int id = 0, slots = 1;
    std::string text;
};

std::string kHzText(double hz) {
    char b[32];
    const double k = hz / 1000;
    if (k >= 10) snprintf(b, sizeof b, "%.0f", k); else snprintf(b, sizeof b, "%.1f", k);
    return b;
}

std::vector<ProfileRow> profileRows() {
    struct Item { int id, slots; double kbps, hz, need; };
    std::vector<Item> items;
    for (dect2::kaalm::ProfileId id : dect2::kaalm::allProfiles()) {
        const auto& p = dect2::kaalm::profileById(id);
        const auto b = dect2::kaalm::computeBudget(p);
        double need = 0;
        for (const auto& i : kaalmProfileInfos()) if (i.id == id) need = i.requiredSnrDb;
        double kbps = b.slots.empty() ? 0 : b.slots[0].netKbps;   // the net rate carries the framing; the profile name says the audio rate ("1x72 stereo")
        double named = 0;
        if (sscanf(p.name, "%*dx%lf", &named) == 1 && named > 0 && named <= kbps * 1.2 && named >= kbps * 0.8) kbps = named;
        items.push_back({(int)id, p.slots, kbps, p.channelHz(), need});
    }
    std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.kbps > b.kbps; });
    std::vector<ProfileRow> out;
    for (int slots = 1; slots <= 2; slots++) {
        ProfileRow h; h.header = true; h.text = slots == 1 ? "One station" : "Two stations (the rate is for each station)"; out.push_back(h);
        for (const Item& it : items) {
            if (it.slots != slots) continue;
            char rate[32], need[32];
            if (it.kbps >= 10) snprintf(rate, sizeof rate, "%.0f", it.kbps); else snprintf(rate, sizeof rate, "%.1f", it.kbps);
            if (it.need > 0) snprintf(need, sizeof need, "~%.0f dB", it.need); else snprintf(need, sizeof need, "-");
            ProfileRow r; r.id = it.id; r.slots = slots;
            r.text = std::string(slots == 2 ? "Two stations, each " : "") + rate + " kbit/s - " + kHzText(it.hz) + " kHz - needs " + need;
            out.push_back(r);
        }
    }
    return out;
}

// Set KAAL_TX_DEBUG=1 to print what Start really configures.
void debugPrint(const KaalmTxConfig& c, bool two, const KaalmTxSettings& k) {
    if (!getenv("KAAL_TX_DEBUG")) return;
    const auto& p = dect2::kaalm::profileById(c.profile);
    const auto b = dect2::kaalm::computeBudget(p);
    fprintf(stderr, "[kaal-tx] profile id=%d (%s) slots=%d layers=%d bandwidth=%.0f Hz level=%.2f two=%d (slotB setting %d)\n", (int)c.profile, p.name, p.slots, p.audioLayers, p.channelHz(), c.level, (int)two, (int)k.slotB);
    for (size_t i = 0; i < b.slots.size(); i++)
        fprintf(stderr, "[kaal-tx]   slot %zu: %zu bytes per superframe (%.1f kbit/s), source=%s name='%s' callsign='%s'\n", i, b.slots[i].infoBytes, b.slots[i].netKbps, c.slot[i].source ? "yes" : "silent", c.slot[i].name.c_str(), c.slot[i].callsign.c_str());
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
    const bool run = P.ctl.running();
    const auto& infos = kaalmProfileInfos();
    auto live = [&](int i) { return run && P.pl[i]; };
    auto liveStatus = [&](int i) { PlaylistStatus st; if (live(i)) st = P.pl[i]->status(); return st; };
    for (int i = 0; i < 2; i++) {
        SlotConfig& sc = s.settings.kaalmSlots[i];
        if (live(i)) { const PlaylistStatus st = liveStatus(i); sc.nowPlaying = nowPlayingFor(st.cur.path, st.cur.title); } else sc.nowPlaying.clear();
    }

    const bool two = dect2::kaalm::profileById((dect2::kaalm::ProfileId)k.profile).slots == 2;
    ImGui::BeginChild("##txpage", ImVec2(0, 0), false);

    // A. One flat list of every profile: one line each, the one-station ones first, then the two-station ones.
    ImGui::TextUnformatted("Choose a profile");
    {
        const std::vector<ProfileRow> rows = profileRows();
        int nHead = 0;
        for (const auto& r : rows) if (r.header) nHead++;
        const float rowH = ImGui::GetTextLineHeightWithSpacing();
        const float listH = std::min(330.f, rowH * (float)rows.size() + nHead * 8.f + 12.f);
        ImGui::BeginDisabled(run);
        if (ImGui::BeginChild("##profiles", ImVec2(0, listH), true)) {
            for (const auto& r : rows) {
                if (r.header) { ImGui::SeparatorText(r.text.c_str()); continue; }
                ImGui::PushID(r.id);
                if (ImGui::Selectable(r.text.c_str(), k.profile == r.id)) { k.profile = r.id; if (r.slots == 2) k.slotB = true; }
                ImGui::PopID();
            }
        }
        ImGui::EndChild();
        ImGui::EndDisabled();
    }

    // B. Occupied width, Start / Stop and the status
    {
        const auto& cur = dect2::kaalm::profileById((dect2::kaalm::ProfileId)k.profile);
        ImGui::Text("Occupies %s kHz", kHzText(cur.channelHz()).c_str());
    }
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
        if (P.ctl.peak() >= 0.999f) ImGui::TextColored(kWarn, "The signal is clipping: lower Level under Options.");
    } else if (!P.msg.empty()) ImGui::TextColored(kWarn, "%s", P.msg.c_str());
    else ImGui::TextUnformatted("Stopped");
    ImGui::EndGroup();
    if (k.toWav) ImGui::TextDisabled("Output: a WAV file (set under Options), nothing is sent to SimTX.");
    else {
        const LinkConfig& l = s.settings.link;
        ImGui::TextDisabled("Sends to SimTX at %s port %d, %.0f Hz. The radio frequency is set in SimTX.", l.host.c_str(), l.port, l.sampleRateHz);
        ImGui::SameLine();
        if (ImGui::SmallButton("SimTX link tab")) s.startTab = 1;
        if (!run && linkTestState() != 1) ImGui::TextColored(kWarn, "SimTX is not connected (start it, then press Test connection on the SimTX link tab). You can still press Start.");
    }

    // C. The stations (one or two, as the chosen profile says)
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

    // D. Options: always visible
    ImGui::SeparatorText("Options");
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
    ImGui::Spacing();
    ImGui::TextUnformatted("Pictures");
    if (drawPictureEditor(P.pics, s.backend, 2000)) P.ctl.setPictures(P.pics.jpegs());   // takes effect at the next segment, also while sending
    ImGui::Spacing();
    ImGui::TextUnformatted("Sweep ID and voice and data mode");
    drawVoiceData(s);
    ImGui::EndChild();
    const int keepProfile = k.profile;   // sanitize() knows only the first six; the list may offer more
    k.sanitize();
    k.profile = offeredProfile(keepProfile);

    const std::string now = k.text();
    if (now != P.saved) {
        dect2::SaveStream(path()) << now;
        P.saved = now;
    }
}

}  // namespace kaalapp
