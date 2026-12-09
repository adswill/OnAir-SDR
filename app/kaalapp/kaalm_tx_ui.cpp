// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the Transmit tab (drawKaalmTx): a flat list of every profile, Start / Stop, the stations and the options, all visible. Plain English texts.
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
    std::shared_ptr<PlaylistSource> pl[kKaalmStationSlots];   // the song lists of the run in progress (kept for Previous / Skip and the track display)
    std::string msg, saved;
    bool loaded = false;
    int src[kKaalmStationSlots] = {};    // per station: 0 File, 1 Live input (station A only)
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

std::string kHzText(double hz) {
    char b[32];
    const double k = hz / 1000;
    if (k >= 10) snprintf(b, sizeof b, "%.0f", k); else snprintf(b, sizeof b, "%.1f", k);
    return b;
}

// Set KAAL_TX_DEBUG=1 to print what Start really configures.
void debugPrint(const KaalmTxConfig& c, int stations) {
    if (!getenv("KAAL_TX_DEBUG")) return;
    const auto& p = dect2::kaalm::profileById(c.profile);
    const auto b = dect2::kaalm::computeBudget(p);
    fprintf(stderr, "[kaal-tx] profile id=%d (%s) slots=%d layers=%d bandwidth=%.0f Hz level=%.2f stations=%d\n", (int)c.profile, p.name, p.slots, p.audioLayers, p.channelHz(), c.level, stations);
    for (size_t i = 0; i < b.slots.size(); i++)
        fprintf(stderr, "[kaal-tx]   slot %zu: %zu bytes per superframe (%.1f kbit/s), source=%s name='%s' callsign='%s'\n", i, b.slots[i].infoBytes, b.slots[i].netKbps, c.slot[i].source ? "yes" : "silent", c.slot[i].name.c_str(), c.slot[i].callsign.c_str());
}

// The link rate this page sends at: the usual rate that carries the chosen signal when 'Match to signal' is on, else the rate of the SimTX link tab.
double linkRateNow(const AppState& s, const KaalmTxSettings& k) {
    const LinkConfig& l = s.settings.link;
    return kaalmLinkRateFor(l.matchSignal, l.sampleRateHz, dect2::kaalm::profileById((dect2::kaalm::ProfileId)k.profile).widthHz());
}

void startMusic(AppState& s, Panel& P) {
    KaalmTxSettings& k = P.set;
    P.msg.clear();
    if (P.src[0] == 0 && s.settings.kaalmSlots[0].tracks.empty()) { P.msg = "Add some songs to station A first."; return; }
    KaalmTxConfig c;
    c.profile = (dect2::kaalm::ProfileId)k.profile;
    const int stations = k.stations;
    for (int i = 0; i < stations && P.msg.empty(); i++) {
        P.pl[i].reset();
        const SlotConfig sc = s.settings.kaalmSlots[i];
        c.slot[i].name = sc.serviceName;
        c.slot[i].callsign = sc.callsign;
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
    c.slotB = stations > 1;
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
    c.sampleRateHz = linkRateNow(s, k);
    debugPrint(c, stations);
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
        else k.sanitize();   // the default profile becomes a variant of the table
        P.saved = k.text();
        for (int i = 0; i < 2; i++)   // a single file chosen before the song lists existed becomes a one-song list
            if (!k.slot[i].file.empty() && s.settings.kaalmSlots[i].tracks.empty()) { s.settings.kaalmSlots[i].tracks.push_back(k.slot[i].file); k.slot[i].file.clear(); }
    }
    static bool perfStarted = false;
    if (!perfStarted && perf::on() && getenv("KAAL_PERF_TX")) { perfStarted = true; P.src[0] = 1; startMusic(s, P); }   // developer: KAAL_PERF=1 KAAL_PERF_TX=1 starts the broadcast (live input, silent with --mute) at once
    const bool run = P.ctl.running();
    if (run) s.live = true;   // the level meter, the song clock and the status move by themselves
    auto live = [&](int i) { return run && P.pl[i]; };
    auto liveStatus = [&](int i) { PlaylistStatus st; if (live(i)) st = P.pl[i]->status(); return st; };
    for (int i = 0; i < kKaalmStationSlots; i++) {
        SlotConfig& sc = s.settings.kaalmSlots[i];
        if (live(i)) { const PlaylistStatus st = liveStatus(i); sc.nowPlaying = nowPlayingFor(st.cur.path, st.cur.title); } else sc.nowPlaying.clear();
    }

    // A. The rate list (the width-variant table for this number of stations; every row stays visible, a row over the width cap is greyed with its reason)
    ImGui::TextUnformatted("Choose a rate and the number of stations");
    const bool strong = !kaalmIsVariant(k.profile) || dect2::kaalm::profileById((dect2::kaalm::ProfileId)k.profile).variant == dect2::kaalm::SignalVariant::Strong;
    {
        ImGui::BeginDisabled(run);
        ImGui::SetNextItemWidth(120);
        if (ImGui::InputInt("Stations", &k.stations, 1, 1)) { k.stations = std::max(1, std::min(kKaalmMaxUiStations, k.stations)); k.profile = (int)kaalmWithStations(k.profile, k.stations); k.sanitize(); }
        ImGui::SameLine(); ImGui::TextDisabled("1 to %d, each with its own name, songs and callsign", kKaalmMaxUiStations);
        int pick = strong ? 0 : 1;
        const bool changed = ImGui::RadioButton("Strong signal (narrower, needs about 18 dB or more)", &pick, 0);
        ImGui::SameLine();
        const bool changed2 = ImGui::RadioButton("Weak signal OK (wider, needs about 10 dB)", &pick, 1);
        const std::vector<KaalmRow> rows = kaalmRows(k.stations, pick == 0, s.settings.link.matchSignal ? 0.0 : s.settings.link.sampleRateHz);
        if (changed || changed2) {   // the same rate in the other variant
            const auto& cur = kaalmIsVariant(k.profile) ? dect2::kaalm::profileById((dect2::kaalm::ProfileId)k.profile) : dect2::kaalm::profileById(dect2::kaalm::widthProfileId(1, 2, dect2::kaalm::SignalVariant::Strong));
            for (const KaalmRow& r : rows) if (r.kbps == cur.netKbps) k.profile = (int)r.id;
        }
        const float rowH = ImGui::GetTextLineHeightWithSpacing();
        if (ImGui::BeginChild("##rates", ImVec2(0, rowH * 7.f + 12.f), true)) {
            for (const KaalmRow& r : rows) {
                ImGui::PushID((int)r.id);
                if (ImGui::Selectable(r.text.c_str(), k.profile == (int)r.id)) k.profile = (int)r.id;   // every row is selectable; a link that is too slow is only mentioned in the line below
                ImGui::PopID();
            }
        }
        ImGui::EndChild();
        ImGui::EndDisabled();
    }

    // B. Occupied width, Start / Stop and the status
    if (kaalmIsVariant(k.profile)) {
        const auto& cur = dect2::kaalm::profileById((dect2::kaalm::ProfileId)k.profile);
        const double rateNow = linkRateNow(s, k);
        if (s.settings.link.matchSignal) ImGui::Text("Occupies %s kHz - link rate follows the signal: %.0f Hz (set SimTX's Bandwidth to this)", kHzText(cur.widthHz()).c_str(), rateNow);
        else ImGui::Text("Occupies %s kHz - link carries up to %s kHz", kHzText(cur.widthHz()).c_str(), kHzText(kaalmLinkCarriesHz(rateNow)).c_str());
        const std::string msg = k.toWav ? std::string() : kaalmLinkMessage(cur, rateNow);   // the one warning of the page; Start is never refused
        if (!msg.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, kWarn); ImGui::TextWrapped("%s", msg.c_str()); ImGui::PopStyleColor(); }
    }
    if (run && !k.toWav) {   // the link takes the signal slower than it is sent: one amber line, gone 3 s after it recovers; Start and Stop work as always
        const LinkThroughputWatch::State lt = P.ctl.linkThroughput();
        if (lt.slow) { ImGui::PushStyleColor(ImGuiCol_Text, kWarn); ImGui::TextWrapped("%s", kaalmSlowLinkMessage(lt.measuredHz, lt.rateHz).c_str()); ImGui::PopStyleColor(); }
    }
    KAAL_PERF("tx C status");
    if (!run) {
        ImGui::BeginDisabled(s.tx.running());
        if (ImGui::Button("Start broadcasting", ImVec2(260, 46))) startMusic(s, P);
        ImGui::EndDisabled();
    } else if (ImGui::Button("Stop", ImVec2(260, 46))) P.ctl.stopAsync();   // never waits: the window stays alive however the link to the transmitter program behaves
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
    } else if (!P.msg.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, kWarn); ImGui::TextWrapped("%s", P.msg.c_str()); ImGui::PopStyleColor(); }   // wraps at the window edge: the stalled-link text is long
    else ImGui::TextUnformatted("Stopped");
    ImGui::EndGroup();
    if (k.toWav) ImGui::TextDisabled("Output: a WAV file (set under Options), nothing is sent to SimTX.");
    else {
        const LinkConfig& l = s.settings.link;
        ImGui::TextDisabled("Sends to SimTX at %s port %d, %.0f Hz. The radio frequency is set in SimTX.", l.host.c_str(), l.port, linkRateNow(s, k));
        ImGui::SameLine();
        if (ImGui::SmallButton("SimTX link tab")) s.startTab = 1;
        if (!run && linkTestState() != 1) ImGui::TextColored(kWarn, "SimTX is not connected (start it, then press Test connection on the SimTX link tab). You can still press Start.");
    }

    // Everything above (rate list, stepper, Start / Stop, status) stays put; the stations and the options scroll below it.
    ImGui::BeginChild("##txpage", ImVec2(0, 0), false);

    // C. One tab per station (Station 1 .. N): name, callsign, songs (station 1 may use the live input)
    ImGui::SeparatorText(k.stations > 1 ? "Stations" : "Station");
    if (ImGui::BeginTabBar("##stationTabs")) {
        for (int i = 0; i < k.stations; i++) {
            char tab[24];
            snprintf(tab, sizeof tab, "Station %d", i + 1);
            if (!ImGui::BeginTabItem(tab)) continue;
            ImGui::BeginChild("##stationBox", ImVec2(0, ImGui::GetFrameHeightWithSpacing() * 8.2f));
            ImGui::BeginDisabled(run);
            drawStationFields(s.settings.kaalmSlots[i], 2 + i);
            if (i == 0) {
                bool liveOn = P.src[0] == 1;
                ImGui::Checkbox("Live input instead of songs", &liveOn);
                P.src[0] = liveOn ? 1 : 0;
            }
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
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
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
    ImGui::Spacing();
    ImGui::TextUnformatted("Pictures");
    if (drawPictureEditor(P.pics, s.backend, 2000)) P.ctl.setPictures(P.pics.jpegs());   // takes effect at the next segment, also while sending
    ImGui::Spacing();
    ImGui::TextUnformatted("Sweep ID and voice and data mode");
    drawVoiceData(s);
    ImGui::EndChild();
    k.sanitize();

    const std::string now = k.text();
    if (now != P.saved) {
        dect2::SaveStream(path()) << now;
        P.saved = now;
    }
}

}  // namespace kaalapp
