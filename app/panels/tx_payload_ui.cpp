// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The signal's own options in step 2 of the transmit panel: what to say (callsign, text, IDs), where the audio / video / file comes from, and the standard's
// own choices, one block per kind of signal (TxPayloadKind). Empty fields fall back to the mode's demo signal; nothing here limits what is typed.
#include "../ui/kit/kit.h"
#include "../ui/ui_common.h"
#include "tx_state.h"
#include "dect2/mesh/mesh_tx.h"
#include "dect2/fm/rds_live.h"
#include "dect2/tx/tx_station.h"
#include "dect2/tx/tx_dtmf.h"
#include "dect2/dmr/dmr_slot_sync.h"
#include "platform/platform.h"
#include "../ui/typography.h"
#include "dect2/hfdig/hfdig_sstv.h"
#include "dect2/hfdig/hfdig_kbd.h"
#include "dect2/cp16/cp16_proto.h"
#include "../ui/cjk_fonts.h"
#include "dect2/tv/videogen.h"
#include "dect2/tv/ts_udp_in.h"
#include "dect2/tv/demo_ts.h"
#include "dect2/drm/drm_xhe_enc.h"
#include "dect2/hdr/hdr_hdc_enc.h"
#include "dect2/engine/updater.h"
#include "dect2/hfdig/hfdig_freedv.h"
#include <filesystem>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace dect2;

namespace txui {

bool isVoiceId(const std::string& id) {
    return id == "fm" || id == "airband" || id == "qo100" ||
           id == "m17" || id == "freedv" || id == "dmr" || id == "p25" || id == "nxdn" ||
           id == "dpmr" || id == "dstar" || id == "tetra" || id == "kaal";
}
bool isFtxId(const std::string& id) {
    return id == "ft8" || id == "ft4" || id == "wspr" || id == "ft2" || id == "jt65" ||
           id == "jt9" || id == "q65" || id == "fst4" || id == "msk144";
}
bool isKbdId(const std::string& id) {
    return id == "olivia" || id == "contestia" || id == "mfsk" || id == "thor" || id == "dominoex" || id == "hell";
}
bool isTvId(const std::string& id) {
    return id == "dvbt2" || id == "dvbt" || id == "atsc" || id == "atsc3" || id == "dab" ||
           id == "isdbt" || id == "dvbs" || id == "dtmb" || id == "dvbc" || id == "dvbc2" || id == "dvbsh" || id == "isdbs";
}

// Mesh (LoRa) transmit: who the message comes from. Nothing here refuses a transmission: problems are listed as warnings.
void meshTxPanel(TxUi& s, bool running) {
    plat::Prefs& pf = plat::basePrefs();
    ImGui::BeginDisabled(running);
    ImGui::SeparatorText(tr("Your node"));
    ImGui::SetNextItemWidth(220 * gUi);
    if (ImGui::InputText(tr("Long name"), s.meshLong, sizeof s.meshLong)) saveStr("tx.meshLong", s.meshLong);
    ImGui::SetNextItemWidth(80 * gUi);
    if (ImGui::InputText(tr("Short name (4)"), s.meshShort, sizeof s.meshShort)) saveStr("tx.meshShort", s.meshShort);
    ImGui::SetNextItemWidth(140 * gUi);
    if (ImGui::InputText(tr("Node ID"), s.meshNode, sizeof s.meshNode)) saveStr("tx.meshNode", s.meshNode);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Like !1a2b3c4d (8 hex digits). Empty: a stable number is made from your callsign, or the long name."));
    ImGui::SetNextItemWidth(160 * gUi);
    if (ImGui::InputText(tr("Callsign (ham)"), s.callsign, sizeof s.callsign)) saveStr("tx.callsign", s.callsign);
    ImGui::SameLine();
    if (ImGui::Checkbox(tr("Callsign in the message"), &s.meshCallInMsg)) pf.setB("tx.meshCallInMsg", s.meshCallInMsg);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Puts \"CALLSIGN: \" in front of the text, so every message identifies you."));
    if (ImGui::Checkbox(tr("Send my node info first"), &s.meshNodeInfo)) pf.setB("tx.meshNodeInfo", s.meshNodeInfo);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Other nodes learn your names from the node info packet, which goes out just before the text."));
    ImGui::SeparatorText(tr("Channel"));
    ImGui::SetNextItemWidth(160 * gUi);
    if (ImGui::InputText(tr("Preset"), s.meshPreset, sizeof s.meshPreset)) saveStr("tx.meshPreset", s.meshPreset);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The modem preset: LongFast, LongSlow, MediumFast, ShortFast, ... (the receiver must use the same)."));
    ImGui::SetNextItemWidth(160 * gUi);
    if (ImGui::InputText(tr("Channel name"), s.meshChan, sizeof s.meshChan)) saveStr("tx.meshChan", s.meshChan);
    ImGui::SetNextItemWidth(300 * gUi);
    if (ImGui::InputText(tr("PSK"), s.meshPsk, sizeof s.meshPsk)) saveStr("tx.meshPsk", s.meshPsk);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("default (the public key), none, or the key as base64 / 32 or 64 hex digits."));
    ImGui::SetNextItemWidth(80 * gUi);
    if (ImGui::SliderInt(tr("Hop limit"), &s.meshHop, 0, 7)) pf.setI("tx.meshHop", s.meshHop);
    ImGui::EndDisabled();
    dect2::MeshTxIdentity id;
    id.longName = s.meshLong; id.shortName = s.meshShort; id.nodeId = s.meshNode; id.channelName = s.meshChan; id.psk = s.meshPsk;
    id.preset = s.meshPreset; id.hopLimit = s.meshHop; id.callsign = s.callsign; id.callsignInMessage = s.meshCallInMsg;
    char nid[16];
    snprintf(nid, sizeof nid, "!%08x", (unsigned)dect2::meshTxNodeNum(id));
    ImGui::TextDisabled("%s %s", tr("Sending as node"), nid);
    for (const std::string& w : dect2::meshTxWarnings(id, s.text)) {
        ImGui::PushTextWrapPos(0);
        ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.f), "%s", tr(w.c_str()));
        ImGui::PopTextWrapPos();
    }
}

// DTMF keypad (tx_dtmf.h) for the analog voice modes: EchoLink / IRLP node control and repeater commands. A key goes out at once while
// transmitting; the sequence box sends a whole string. The tone and gap lengths, level and twist are under Advanced and kept in the settings.
void dtmfKeypadRow(bool running) {
    auto& q = dect2::TxDtmfQueue::global();
    static bool init = false;
    static dect2::TxDtmfTiming t;
    static char seq[64] = "";
    if (!init) {
        init = true;
        t.toneMs = plat::prefs().getD("tx.dtmf.toneMs", 100);
        t.gapMs = plat::prefs().getD("tx.dtmf.gapMs", 100);
        t.levelPct = plat::prefs().getD("tx.dtmf.levelPct", 35);
        t.twistDb = plat::prefs().getD("tx.dtmf.twistDb", 0);
        q.setTiming(t);
    }
    if (!running && (q.pending() > 0 || !q.sent().empty())) q.clear();   // nothing waits for the next transmission
    if (!typo::collapsingHeader(trw("DTMF keypad (EchoLink, IRLP, repeater commands)"))) return;
    if (!running) ImGui::TextDisabled("%s", tr("Press START TRANSMITTING first: the keys go out while you transmit."));
    ImGui::BeginDisabled(!running);
    static const char* rows[4] = {"123A", "456B", "789C", "*0#D"};
    const float w = 36 * gUi;
    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 4; c++) {
            if (c) ImGui::SameLine();
            char lb[16]; snprintf(lb, sizeof lb, "%c##dtmf%d%d", rows[r][c], r, c);
            if (ImGui::Button(lb, ImVec2(w, w))) q.push(std::string(1, rows[r][c]));
        }
    }
    ImGui::SetNextItemWidth(200 * gUi);
    const bool enter = ImGui::InputText(tr("Key sequence"), seq, sizeof seq, ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine();
    if ((ImGui::Button(tr("Send keys")) || enter) && seq[0]) q.push(seq);
    ImGui::EndDisabled();
    if (running) {
        const std::string sent = q.sent();
        ImGui::TextDisabled("%s %s   %s %d", tr("Sent:"), sent.empty() ? "-" : sent.c_str(), tr("Waiting:"), (int)q.pending());
    }
    ImGui::TextDisabled("%s", tr("EchoLink: a node number connects, # disconnects, 08 reads the status (the node's own commands apply)."));
    if (ImGui::TreeNode(trw("Advanced: DTMF timing and level"))) {
        auto sliderD = [](const char* lb, double* v, double lo, double hi, const char* f) { return ImGui::SliderScalar(lb, ImGuiDataType_Double, v, &lo, &hi, f); };
        bool ch = false;
        ImGui::SetNextItemWidth(160 * gUi);
        ch |= sliderD(tr("Tone length (ms)"), &t.toneMs, 40, 500, "%.0f");
        ImGui::SetNextItemWidth(160 * gUi);
        ch |= sliderD(tr("Gap between keys (ms)"), &t.gapMs, 40, 500, "%.0f");
        ImGui::SetNextItemWidth(160 * gUi);
        ch |= sliderD(tr("Level of each tone (%)"), &t.levelPct, 5, 50, "%.0f");
        ImGui::SetNextItemWidth(160 * gUi);
        ch |= sliderD(tr("Twist: high tone above low (dB)"), &t.twistDb, -6, 6, "%.1f");
        if (ch) {
            q.setTiming(t);
            plat::prefs().setD("tx.dtmf.toneMs", t.toneMs);
            plat::prefs().setD("tx.dtmf.gapMs", t.gapMs);
            plat::prefs().setD("tx.dtmf.levelPct", t.levelPct);
            plat::prefs().setD("tx.dtmf.twistDb", t.twistDb);
        }
        ImGui::TreePop();
    }
}

// DMR slot sync (dmr_slot_sync.h, TS 102 361-1 4.4.1): listen to the repeater's output in the DMR receiver first, then the first burst waits for
// the inbound slot of the chosen timeslot. One checkbox on top; the channel timing and the radio's latency under Advanced.
void dmrSlotSyncRow(TxUi& s) {
    if (!s.dmrSyncLoaded) {
        s.dmrSyncLoaded = true;
        s.dmrSlotSync = plat::prefs().getD("tx.dmr.slotSync", 1) > 0.5;
        s.dmrAligned = plat::prefs().getD("tx.dmr.aligned", 0) > 0.5;
        s.dmrLatencyMs = plat::prefs().getD("tx.dmr.latencyMs", 0);
    }
    if (ImGui::Checkbox(tr("Sync to the repeater's time slots (listen first)"), &s.dmrSlotSync)) plat::prefs().setD("tx.dmr.slotSync", s.dmrSlotSync ? 1 : 0);
    if (s.dmrSlotSync) {
        const dect2::DmrSlotClock::Fit f = dect2::DmrSlotClock::global().fit();
        const double age = dect2::dmrSteadySec() - f.lastSec;
        const int in = dect2::DmrSlotClock::inboundSlot(s.slot == 2 ? 2 : 1, s.dmrAligned);
        if (f.ok && age < 10) {
            const int busy = f.busy[in - 1];
            ImGui::TextDisabled(tr("Repeater timing heard %.1f s ago (%d bursts, %.2f ms): transmits in inbound slot %d%s"), age, f.used, f.rmsMs, in,
                                busy == 1 ? tr(", which the repeater reports busy") : "");
        } else {
            ImGui::TextDisabled("%s", tr("Repeater not heard in the last 10 s: open the DMR receiver on the repeater's output first, or the call starts at once (wakes the repeater)."));
        }
    }
    if (ImGui::TreeNode(trw("Advanced: DMR slot timing"))) {
        if (ImGui::Checkbox(tr("Aligned channel timing (the repeater pairs inbound slot 2 with outbound slot 1)"), &s.dmrAligned)) plat::prefs().setD("tx.dmr.aligned", s.dmrAligned ? 1 : 0);
        ImGui::SetNextItemWidth(160 * gUi);
        double lo = -100, hi = 200;
        if (ImGui::SliderScalar(tr("Radio latency to the air (ms)"), ImGuiDataType_Double, &s.dmrLatencyMs, &lo, &hi, "%.2f")) plat::prefs().setD("tx.dmr.latencyMs", s.dmrLatencyMs);
        ImGui::TextDisabled("%s", tr("The receive and transmit buffering of the radio, from the moment OnAir SDR hands over the samples to the air. Adjust until the repeater takes the call."));
        ImGui::TreePop();
    }
}

// The station's song list (tx_station.h): it plays as the sound, FM sends each song over RDS, the remote API controls it too
void songListRow() {
    dect2::TxStation& st = dect2::TxStation::global();
    static std::string msg;
    static char folder[512] = "";
    if (!folder[0]) snprintf(folder, sizeof folder, "%s", st.folder().c_str());
    std::string err;
    ImGui::TextDisabled("%s", tr("The songs play in turn. FM sends each song's artist and title over RDS. The remote API controls the list too (/api/v1/tx/songs)."));
    if (ImGui::Button(tr("Add a song…"))) { const std::string p = openFileDialog(); if (!p.empty() && !st.addFile(p, 0, err)) msg = err; }
    ImGui::SameLine();
    if (ImGui::Button(tr("Add the music folder"))) { const int n = st.addAllFromFolder(0); msg = n ? std::string() : std::string(tr("The music folder has no songs.")); }
    ImGui::SameLine();
    if (ImGui::Button(tr("Previous##songs")) && !st.previous(err)) msg = err;
    ImGui::SameLine();
    if (ImGui::Button(tr("Next##songs")) && !st.next(err)) msg = err;
    ImGui::SameLine();
    if (ImGui::Button(tr("Clear##songs"))) st.clear();
    bool sh = st.shuffle();
    if (ImGui::Checkbox(tr("Shuffle"), &sh)) st.setShuffle(sh);
    ImGui::SameLine();
    const char* rep[] = {tr("Repeat the list"), tr("Repeat one song"), tr("Play the list once")};
    int ri = (int)st.repeat();
    ImGui::SetNextItemWidth(180 * gUi);
    if (ImGui::Combo("##repeat", &ri, rep, 3)) st.setRepeat((dect2::TxRepeat)ri);
    const std::vector<dect2::TxSong> songs = st.songs();
    const int cur = st.current();
    if (songs.empty()) ImGui::TextDisabled("%s", tr("No songs yet."));
    else if (ImGui::BeginChild("##songlist", ImVec2(0, std::min(8, (int)songs.size()) * ImGui::GetFrameHeightWithSpacing() + 4 * gUi), true)) {
        int drop = 0;
        for (int i = 0; i < (int)songs.size(); i++) {
            ImGui::PushID(i);
            if (ImGui::SmallButton("x")) drop = i + 1;
            ImGui::SameLine();
            const dect2::TxSong& so = songs[(size_t)i];
            const std::string line = std::to_string(i + 1) + ". " + (so.artist.empty() ? so.title : so.artist + " - " + so.title);
            if (ImGui::Selectable(line.c_str(), cur == i + 1, ImGuiSelectableFlags_AllowDoubleClick) && ImGui::IsMouseDoubleClicked(0) && !st.play(i + 1, err)) msg = err;
            ImGui::PopID();
        }
        if (drop && !st.remove(drop, err)) msg = err;
    }
    if (!songs.empty()) ImGui::EndChild();
    const dect2::TxNowPlaying np = st.nowPlaying();
    if (!np.title.empty()) ImGui::Text("%s %s", tr("Now playing:"), (np.artist.empty() ? np.title : np.artist + " - " + np.title).c_str());
    ImGui::SetNextItemWidth(320 * gUi);
    if (ImGui::InputText(tr("Music folder"), folder, sizeof folder, ImGuiInputTextFlags_EnterReturnsTrue)) { plat::basePrefs().setS("tx.station.folder", folder); stationFolderLoad(); }
    ImGui::SameLine();
    if (ImGui::Button(tr("Browse…##musicfolder"))) {
        const std::string p = plat::openFolderDialog();
        if (!p.empty()) { snprintf(folder, sizeof folder, "%s", p.c_str()); plat::basePrefs().setS("tx.station.folder", folder); stationFolderLoad(); }
    }
    if (!msg.empty()) ImGui::TextDisabled("%s", tr(msg.c_str()));
}

void audioSourceRow(TxUi& s, bool running) {
    const char* src[] = {tr("Microphone"), tr("WAV / MP3 file"), tr("1 kHz test tone"), tr("Silence"), tr("Song list")};
    const bool songsOn = s.audioSrc == 1 && dect2::txIsSongListSpec(s.file);
    ImGui::SetNextItemWidth(220 * gUi);
    if (ImGui::BeginCombo(tr("Audio input"), src[songsOn ? 4 : std::max(0, std::min(3, s.audioSrc))])) {
        for (int i = 0; i < 5; i++) {
            const bool sel = i == 4 ? songsOn : s.audioSrc == i && !songsOn;
            if (!ImGui::Selectable(src[i], sel)) continue;
            if (i == 4) { s.audioSrc = 1; snprintf(s.file, sizeof s.file, "%s", dect2::kTxSongListSpec); }
            else { if (dect2::txIsSongListSpec(s.file)) s.file[0] = 0; s.audioSrc = i; }
        }
        ImGui::EndCombo();
    }
    if (s.audioSrc == 0) {
        const auto devs = listAudioInputs();
        const char* cur = s.audioDevice.empty() ? tr("Default input") : s.audioDevice.c_str();
        ImGui::SetNextItemWidth(280 * gUi);
        if (ImGui::BeginCombo(tr("Input device"), cur)) {
            for (const auto& d : devs) {
                const bool sel = s.audioDevice == d.id;
                if (ImGui::Selectable(d.name.c_str(), sel)) s.audioDevice = d.id;
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        ImGui::Checkbox(tr("Mute"), &s.audioMute);
        ImGui::SetNextItemWidth(180 * gUi);
        ImGui::SliderFloat(tr("Mic level"), &s.micGain, 0.f, 2.f, "%.2f");
        ImGui::TextDisabled("%s", tr("The microphone starts only when you press START TRANSMITTING."));
    } else if (s.audioSrc == 1 && dect2::txIsSongListSpec(s.file)) {
        songListRow();
    } else if (s.audioSrc == 1) {
        ImGui::SetNextItemWidth(320 * gUi);
        ImGui::InputText(tr("Audio file"), s.file, sizeof s.file);
        ImGui::SameLine();
        if (ImGui::Button(tr("Browse…##audio"))) { const std::string p = openFileDialog(); if (!p.empty()) snprintf(s.file, sizeof s.file, "%s", p.c_str()); }
    }
    if (running) {
        const float pk = s.session.stats().audioPeak;
        if (kit::dialsOn()) { kit::DialSpec d; d.warnAt = 0.7f; d.errorAt = 0.95f; d.text = tr("Mic level"); kit::dial("##miclevel", pk, ImVec2(220 * gUi, 0), d); }
        else { kit::LevelSpec sp; sp.warnAt = 0.7f; sp.errorAt = 0.95f; sp.clip = pk >= 0.99f; kit::levelText("##miclevel", pk, ImVec2(220 * gUi, 0), tr("Mic level"), sp); }
    }
    // the keypad where the audio goes out as analog voice (NFM / AM / SSB); broadcast FM and the vocoders do not carry it
    if (s.modeId != "fm" && (s.analogVoice || s.modeId == "airband" || s.modeId == "qo100")) dtmfKeypadRow(running);
}

// Hellschreiber: the font file for characters the built-in glyphs cannot draw (Chinese, Japanese, Korean, symbols). Under Advanced; empty = built in.
void hellFontRow() {
    static bool init = false;
    static char path[512] = "";
    static std::string msg;
    auto apply = [&](const std::string& p) {
        std::string err;
        if (dect2::kbd::hellLoadUserFont(p, err)) { msg = p.empty() ? std::string() : std::string(tr("Font loaded.")); plat::prefs().setS("hellFont", p); }
        else { msg = tr(err.c_str()); }
    };
    if (!init) { init = true; snprintf(path, sizeof path, "%s", plat::prefs().getS("hellFont", "").c_str()); if (path[0]) apply(path); }
    if (!ImGui::TreeNode(trw("Advanced: font for other scripts"))) return;
    helpHint(tr("Which characters"), tr("Letters, digits, accented Latin, Cyrillic and Greek are built in. For Chinese, Japanese, Korean or symbols choose a .ttf or .otf font file that has them "
                                "(for example GNU Unifont or Noto Sans CJK, downloaded from their own sites; OnAir SDR does not ship it). Characters the font lacks stay '?'."));
    ImGui::SetNextItemWidth(320 * gUi);
    ImGui::InputText(tr("Font file"), path, sizeof path);
    ImGui::SameLine();
    if (ImGui::Button(tr("Browse…##hellfont"))) { const std::string p = openFileDialog(); if (!p.empty()) snprintf(path, sizeof path, "%s", p.c_str()); }
    if (ImGui::Button(tr("Use this font"))) apply(path);
    ImGui::SameLine();
    if (ImGui::Button(tr("Built-in glyphs only"))) { path[0] = 0; apply(""); }
    if (!msg.empty()) ImGui::TextDisabled("%s", tr(msg.c_str()));
    ImGui::TreePop();
}

// CP16: the characters are drawn with the font of the mode's screen (the bundled Chinese font, or the file chosen under its Advanced)
void cp16FontRow() {
    static bool init = false;
    if (!init) {
        init = true;
        std::string err;
        dect2::cp16::setDefaultFontData(cjk::regularFontData(), "Noto Sans CJK SC", err);
        const std::string p = plat::prefs().getS("cp16Font", "");
        if (!p.empty()) dect2::cp16::loadFontFile(p, err);
    }
    ImGui::TextDisabled("%s %s", tr("Font:"), dect2::cp16::fontName().c_str());
}

void browseFile(TxUi& s, const char* id) {
    const std::string p = openFileDialog();
    if (!p.empty()) snprintf(s.file, sizeof s.file, "%s", p.c_str());
    (void)id;
}

void fileRow(TxUi& s, const char* label, const char* btnId) {
    ImGui::SetNextItemWidth(220 * gUi);
    ImGui::InputText(label, s.file, sizeof s.file);
    ImGui::SameLine();
    if (ImGui::Button(btnId)) browseFile(s, btnId);
}

// Advanced > Signal generators > Digital video generator, as the video source: its running stream (Output: Transmitter) is read by the name generator:N
void generatorPick(TxUi& s) {
    ImGui::TextDisabled("%s", tr("Video generator:"));
    for (int i = 1; i <= 4; i++) {
        ImGui::SameLine();
        const std::string spec = dect2::vgen::generatorSpec(i);
        const bool on = spec == s.file;
        char lb[40]; snprintf(lb, sizeof lb, "%d%s##tvgen%d", i, dect2::vgen::generatorQueued(i) > 0 ? " *" : "", i);
        if (ImGui::SmallButton(lb)) snprintf(s.file, sizeof s.file, "%s", on ? "" : spec.c_str());
    }
    { ImGui::SameLine(); ImGui::TextDisabled("(?)"); if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Uses the stream of a generator of Advanced > Signal generators > Digital video generator whose output is \"Transmitter\" (* = it is sending now). Start it there; click again to clear.")); }
}

// A live transport stream sent to this computer (OBS, ffmpeg, VLC): the same "video file" field takes udp://@:1234 (core: tv/ts_udp_in.h)
void udpPick(TxUi& s, bool running) {
    const bool on = dect2::isTsUdpSpec(s.file);
    ImGui::TextDisabled("%s", tr("Live UDP stream:"));
    ImGui::SameLine();
    if (ImGui::SmallButton(on ? tr("Clear##tvudp") : tr("Listen on udp://@:1234##tvudp"))) snprintf(s.file, sizeof s.file, "%s", on ? "" : "udp://@:1234");
    ImGui::SameLine(); ImGui::TextDisabled("(?)");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Send an MPEG-TS stream here from OBS, ffmpeg or another program, for example ffmpeg ... -f mpegts udp://127.0.0.1:1234. Type the address in the video file field to change the port or to join a multicast group (udp://239.1.1.1:1234); RTP works too. When nothing arrives the transmitter sends null packets, when too much arrives the oldest packets are dropped."));
    if (on && running) {
        const dect2::TsUdpStats u = dect2::tsUdpLastStats();
        if (u.running) ImGui::TextDisabled(tr("Listening on %s: %llu packets in, %llu queued, %llu null packets inserted, %llu dropped, %llu re-syncs"), u.address.c_str(), (unsigned long long)u.packets, (unsigned long long)u.queued, (unsigned long long)u.nullsInserted, (unsigned long long)u.dropped, (unsigned long long)u.resyncs);
    }
}

void analogNfmBox(TxUi& s, bool running) {
    if (s.modeId == "general")   // the general receiver sends the audio with the modulation its test signal is set to (#373)
        ImGui::Checkbox(tr("Send the microphone or a file with the modulation above, instead of the test signal"), &s.analogVoice);
    else ImGui::Checkbox(tr("Send analog NFM of the microphone or a file instead of the test scene"), &s.analogVoice);
    if (s.analogVoice) audioSourceRow(s, running);
}

// Per-programme encoding (#458) is remembered per input: a video file or a camera. The test card and the generator have none.
std::string svcSourceKey(const TxUi& s, int i) {
    if (s.svcSrc[i] == 1) return s.svcFile[i][0] ? std::string("file:") + s.svcFile[i] : std::string();
    if (s.svcSrc[i] == 2) return s.svcCam[i][0] ? std::string("cam:") + s.svcCam[i] : std::string();
    return std::string();
}

std::string svcEncPrefKey(const std::string& src) {
    uint64_t h = 1469598103934665603ull;   // FNV-1a: the same key on every run
    for (unsigned char c : src) { h ^= c; h *= 1099511628211ull; }
    char b[40];
    snprintf(b, sizeof b, "tx.svcenc.%016llx", (unsigned long long)h);
    return b;
}

// The settings this source had last time, or the defaults when it has none.
void loadSvcEnc(TxUi& s, int i) {
    int v[4] = {0, 0, 0, 0};
    sscanf(plat::basePrefs().getS(svcEncPrefKey(s.svcEncFor[i]).c_str(), "").c_str(), "%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3]);
    s.svcRes[i] = v[0]; s.svcCodec[i] = v[1]; s.svcVKbps[i] = v[2]; s.svcAKbps[i] = v[3];
}

void saveSvcEnc(const TxUi& s, int i) {
    if (s.svcEncFor[i].empty()) return;
    char b[64];
    snprintf(b, sizeof b, "%d,%d,%d,%d", s.svcRes[i], s.svcCodec[i], s.svcVKbps[i], s.svcAKbps[i]);
    plat::basePrefs().setS(svcEncPrefKey(s.svcEncFor[i]).c_str(), b);
}

void muxIdentity(TxUi& s) {
    // the label left of its field, as in Settings (it sat on the right, which is hard to scan); the id stays the label
    auto lrow = [](const char* label, float w) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(tr(label));
        ImGui::SameLine(std::max(std::floor(180 * gUi), ImGui::GetItemRectSize().x + 12 * gUi));
        ImGui::SetNextItemWidth(w * gUi);
        return std::string("##") + label;
    };
    typo::separatorText(tr("Multiplex"));
    ImGui::InputText(lrow(tr("Network name"), 200).c_str(), s.network, sizeof s.network);
    ImGui::InputText(lrow(tr("Provider"), 200).c_str(), s.provider, sizeof s.provider);
    ImGui::InputInt(lrow(tr("First service ID"), 100).c_str(), &s.serviceId);
    if (s.serviceId < 1) s.serviceId = 1;
    if (ImGui::SliderInt(lrow(tr("Services"), 120).c_str(), &s.nsvc, 1, 4)) s.nsvc = std::max(1, std::min(4, s.nsvc));
    ImGui::PushTextWrapPos(0);   // it was cut at the right edge
    ImGui::TextDisabled("%s", tr("Each service is its own programme (own video and audio PIDs in the PAT / PMT / SDT). The whole-mux MPEG-TS above, if set, replaces this."));
    ImGui::PopTextWrapPos();
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));   // wrapped: it is long
    helpHint(tr("Video generator source"), tr("Source \"Video generator\": the live stream of Advanced > Signal generators > Digital video generator N (Output: Transmitter), e.g. the same picture in H.264 and in H.265. Then only the generator services are sent."));
    ImGui::PopStyleColor();
    const auto cams = listVideoInputs();
    for (int i = 0; i < s.nsvc; i++) {
        char lb[48];
        snprintf(lb, sizeof lb, "%s %d", tr("Service name"), i + 1);
        ImGui::InputText(lrow(lb, 220).c_str(), s.svc[i], sizeof s.svc[i]);
        const char* srcn[] = {tr("Test card"), tr("Video file"), tr("Camera / capture card"), tr("Video generator")};
        snprintf(lb, sizeof lb, "%s %d", tr("Programme source"), i + 1);
        if (ImGui::BeginCombo(lrow(lb, 220).c_str(), srcn[std::max(0, std::min(3, s.svcSrc[i]))])) {
            for (int k = 0; k < 4; k++) if (ImGui::Selectable(srcn[k], s.svcSrc[i] == k)) s.svcSrc[i] = k;
            ImGui::EndCombo();
        }
        if (s.svcSrc[i] == 3) {   // a Digital video generator as this programme (#492): the transmitter remuxes the generators' streams
            snprintf(lb, sizeof lb, "%s %d", tr("Generator"), i + 1);
            const int cur = std::max(1, std::min(dect2::vgen::kMaxInstances, s.svcGen[i]));
            const std::string curName = std::to_string(cur) + (dect2::vgen::generatorRate(cur) > 0 ? " *" : "");
            if (ImGui::BeginCombo(lrow(lb, 120).c_str(), curName.c_str())) {
                for (int g = 1; g <= dect2::vgen::kMaxInstances; g++) {
                    const std::string n = std::to_string(g) + (dect2::vgen::generatorRate(g) > 0 ? " *" : "");
                    if (ImGui::Selectable(n.c_str(), g == cur)) s.svcGen[i] = g;
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("(?)");
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("* = it is sending to the transmitter now. Start it in Advanced > Signal generators > Digital video generator with Output \"Transmitter\" and the same number. An empty service name takes the generator's own. Its mux rate is its share of the channel."));
        }
        if (s.svcSrc[i] != 3) {   // the encoder of this programme (#458); a generator programme is encoded by its generator
            const std::string src = svcSourceKey(s, i);
            if (src != s.svcEncFor[i]) { s.svcEncFor[i] = src; if (!src.empty()) loadSvcEnc(s, i); }
            const int e0[4] = {s.svcRes[i], s.svcCodec[i], s.svcVKbps[i], s.svcAKbps[i]};
            static const char* resn[] = {"Default (640x360)", "1920x1080", "1280x720", "720x576", "720x480"};
            static const char* codn[] = {"MPEG-2", "H.264", "HEVC (H.265)"};
            snprintf(lb, sizeof lb, "%s %d", tr("Resolution"), i + 1);
            if (ImGui::BeginCombo(lrow(lb, 160).c_str(), resn[std::max(0, std::min(4, s.svcRes[i]))])) {
                for (int k = 0; k < 5; k++) if (ImGui::Selectable(resn[k], s.svcRes[i] == k)) s.svcRes[i] = k;
                ImGui::EndCombo();
            }
            snprintf(lb, sizeof lb, "%s %d", tr("Video codec"), i + 1);
            if (ImGui::BeginCombo(lrow(lb, 160).c_str(), codn[std::max(0, std::min(2, s.svcCodec[i]))])) {
                for (int k = 0; k < 3; k++) {
                    const bool have = dect2::muxCodecAvailable(k);
                    ImGui::BeginDisabled(!have);
                    if (ImGui::Selectable(codn[k], s.svcCodec[i] == k)) s.svcCodec[i] = k;
                    ImGui::EndDisabled();
                    if (!have && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("This build has no encoder for it. Patented codecs are not shipped with OnAir SDR; a system FFmpeg that has one is used."));
                }
                ImGui::EndCombo();
            }
            if (dect2::muxCodecNotCarried(s.modeId == "atsc", s.svcCodec[i])) {
                ImGui::SameLine();
                ImGui::TextColored(pal::warnAmber(), "%s", tr("ATSC 1.0 receivers only play MPEG-2 video"));
            }
            snprintf(lb, sizeof lb, "%s %d", tr("Video bit rate"), i + 1);
            const char* vm[] = {tr("Default (1200 kbit/s)"), tr("Auto (share of the channel)"), tr("Custom")};
            int mode = s.svcVKbps[i] < 0 ? 1 : s.svcVKbps[i] > 0 ? 2 : 0;
            if (ImGui::BeginCombo(lrow(lb, 200).c_str(), vm[mode])) {
                for (int k = 0; k < 3; k++) if (ImGui::Selectable(vm[k], mode == k)) s.svcVKbps[i] = k == 0 ? 0 : k == 1 ? -1 : (s.svcVKbps[i] > 0 ? s.svcVKbps[i] : 1200);
                ImGui::EndCombo();
            }
            if (s.svcVKbps[i] > 0) {
                ImGui::SameLine();
                snprintf(lb, sizeof lb, "kbit/s##vk%d", i);
                ImGui::SetNextItemWidth(100 * gUi);   // beside the bit rate choice, its unit on the right
                ImGui::InputInt(lb, &s.svcVKbps[i], 100, 1000);
                s.svcVKbps[i] = std::max(100, std::min(100000, s.svcVKbps[i]));
            }
            snprintf(lb, sizeof lb, "%s %d", tr("Audio bit rate (kbit/s)"), i + 1);
            if (ImGui::InputInt(lrow(lb, 100).c_str(), &s.svcAKbps[i], 16, 64)) s.svcAKbps[i] = s.svcAKbps[i] <= 0 ? 0 : dect2::muxAudioKbps(s.svcAKbps[i]);
            if (s.svcAKbps[i] == 0) { ImGui::SameLine(); ImGui::TextDisabled("%s", tr("0 = default (128)")); }
            if (s.modeId == "atsc") ImGui::TextDisabled("%s", tr("The sound is MP2; ATSC receivers may expect AC-3."));
            if (e0[0] != s.svcRes[i] || e0[1] != s.svcCodec[i] || e0[2] != s.svcVKbps[i] || e0[3] != s.svcAKbps[i]) saveSvcEnc(s, i);
        }
        if (s.svcSrc[i] == 1) {
            snprintf(lb, sizeof lb, "%s %d", tr("Video file"), i + 1);
            ImGui::InputText(lrow(lb, 220).c_str(), s.svcFile[i], sizeof s.svcFile[i]);
            ImGui::SameLine();
            snprintf(lb, sizeof lb, "%s##svcfile%d", tr("Browse…"), i);
            if (ImGui::Button(lb)) { const std::string p = openFileDialog(); if (!p.empty()) snprintf(s.svcFile[i], sizeof s.svcFile[i], "%s", p.c_str()); }
        } else if (s.svcSrc[i] == 2) {
            snprintf(lb, sizeof lb, "%s %d", tr("Camera"), i + 1);
            const char* cur = tr("Default camera");
            for (const auto& d : cams) if (s.svcCam[i][0] && std::string(s.svcCam[i]) == d.id) { cur = d.name.c_str(); break; }
            if (ImGui::BeginCombo(lrow(lb, 280).c_str(), cur)) {
                if (ImGui::Selectable(tr("Default camera"), s.svcCam[i][0] == 0)) s.svcCam[i][0] = 0;
                for (const auto& d : cams) {
                    const bool sel = std::string(s.svcCam[i]) == d.id;
                    if (ImGui::Selectable(d.name.c_str(), sel)) snprintf(s.svcCam[i], sizeof s.svcCam[i], "%s", d.id.c_str());
                }
                ImGui::EndCombo();
            }
        }
    }
}

// The DVB standard of the TV list entry, the digital video generator as the source, and what was done with the file last time
void tvExtras(TxUi& s, const TxModeSpec& mode, bool running) {
    const std::string id = mode.id ? mode.id : "";
    generatorPick(s);
    udpPick(s, running);
    if (!s.fileNote.empty()) ImGui::TextWrapped("%s", tr(s.fileNote.c_str()));   // also the refused HD Radio logo
    if (id == "dvbt2" || id == "dvbt") {
        const char* dvb[] = {"DVB-T2", "DVB-T"};
        const int vi = s.dvbVariant == 2 ? 1 : 0;
        ImGui::SetNextItemWidth(120 * gUi);
        if (ImGui::BeginCombo(tr("DVB standard"), dvb[vi])) {
            if (ImGui::Selectable("DVB-T2", vi == 0)) { s.dvbVariant = 1; s.modeId = "dvbt2"; }
            if (ImGui::Selectable("DVB-T", vi == 1)) { s.dvbVariant = 2; s.modeId = "dvbt"; }
            ImGui::EndCombo();
        }
    }
}

void atvPicture(TxUi& s) {
    const char* vsrc[] = {tr("Test card / bars / ramp"), tr("Video file"), tr("Camera / capture card")};
    ImGui::SetNextItemWidth(240 * gUi);
    if (ImGui::BeginCombo(tr("Picture source"), vsrc[std::max(0, std::min(2, s.videoSrc))])) {
        for (int i = 0; i < 3; i++) if (ImGui::Selectable(vsrc[i], s.videoSrc == i)) {
            // a video file: its own sound on the sound carrier (the tone stayed before, and the file box is shared, so another sound file replaced the video)
            if (i == 1 && s.videoSrc != 1 && s.audioSrc != 0) { s.audioSrc = 1; s.synth.modeOpt[3] = 0; }
            else if (i != 1 && s.videoSrc == 1 && s.audioSrc == 1) { s.audioSrc = 2; s.synth.modeOpt[3] = 0; }   // the video's sound has no video now
            s.videoSrc = i;
        }
        ImGui::EndCombo();
    }
    if (s.videoSrc == 1) {
        ImGui::SetNextItemWidth(220 * gUi);
        ImGui::InputText(tr("Video file"), s.file, sizeof s.file);
        ImGui::SameLine();
        if (ImGui::Button(tr("Browse…##atvvid"))) { const std::string p = openFileDialog(); if (!p.empty()) { snprintf(s.file, sizeof s.file, "%s", p.c_str()); if (s.audioSrc != 0) { s.audioSrc = 1; s.synth.modeOpt[3] = 0; } } }
        int gid = 0;
        const bool wasGen = dect2::vgen::parseGeneratorSpec(s.file, gid);
        generatorPick(s);
        if (!wasGen && dect2::vgen::parseGeneratorSpec(s.file, gid) && s.audioSrc == 2) { s.audioSrc = 1; s.synth.modeOpt[3] = 0; }   // its sound too (#545)
    } else if (s.videoSrc == 2) {
        const auto cams = listVideoInputs();
        const char* cur = tr("Default camera");
        for (const auto& d : cams) if (s.videoDevice[0] && std::string(s.videoDevice) == d.id) { cur = d.name.c_str(); break; }
        ImGui::SetNextItemWidth(280 * gUi);
        if (ImGui::BeginCombo(tr("Camera / capture card"), cur)) {
            if (ImGui::Selectable(tr("Default camera"), s.videoDevice[0] == 0)) s.videoDevice[0] = 0;
            for (const auto& d : cams) {
                const bool sel = std::string(s.videoDevice) == d.id;
                if (ImGui::Selectable(d.name.c_str(), sel)) snprintf(s.videoDevice, sizeof s.videoDevice, "%s", d.id.c_str());
            }
            ImGui::EndCombo();
        }
        ImGui::TextDisabled("%s", tr("The camera starts only when you press TRANSMIT."));
    }
}

void atvSound(TxUi& s, bool running) {
    int gid = 0;
    const bool gen = s.videoSrc == 1 && dect2::vgen::parseGeneratorSpec(s.file, gid);   // the picture of a video generator: the file is its sound (#545)
    const bool vidFile = s.videoSrc == 1 && !gen;   // the picture is a video file: its own sound is the file choice (one file box for both)
    const char* sndn[] = {"1 kHz tone (with gaps)", "melody", "sound carrier only", "no sound carrier", "microphone", gen ? tr("Sound of the video generator") : vidFile ? tr("Sound of the video file") : "WAV / MP3 file",
                          tr("Sync beep (with the test card's flash)")};
    const int snd = s.audioSrc == 0 ? 4 : s.audioSrc == 1 ? 5 : s.synth.modeOpt[3] == 5 ? 6 : std::max(0, std::min(3, s.synth.modeOpt[3]));
    ImGui::SetNextItemWidth(220 * gUi);
    if (ImGui::BeginCombo(tr("Sound carrier"), sndn[snd])) {
        for (int i = 0; i < 7; i++) if (ImGui::Selectable(sndn[i], i == snd)) {
            if (i < 4 || i == 6) { s.audioSrc = 2; s.synth.modeOpt[3] = i == 6 ? 5 : i; }
            else { s.audioSrc = i == 4 ? 0 : 1; s.synth.modeOpt[3] = 0; }
        }
        ImGui::EndCombo();
    }
    if (snd == 6) ImGui::TextDisabled("%s", tr("A short beep at each whole second, when the white square beside the circle flashes: watch and listen to see whether sound and picture are in step."));
    if (gen && s.audioSrc == 1) ImGui::TextDisabled("%s", tr("The sound the video generator encodes (its Sound setting), live."));
    else if (vidFile && s.audioSrc == 1) ImGui::TextDisabled("%s", tr("The video's own soundtrack. A video without sound sends silence."));
    else if (s.audioSrc == 0 || s.audioSrc == 1) audioSourceRow(s, running);
}

void liveRds(bool running) {
    auto& L = RdsLive::global();
    if (running) ImGui::TextDisabled("%s", tr("On the air: changes to the name, text and PI are sent with the next RDS group."));
    if (!typo::collapsingHeader(trw("Live RDS control (programme type, flags, clock, network commands)"))) return;
    RdsState st = L.get();
    if (ImGui::SliderInt(tr("Programme type (PTY)"), &st.pty, 0, 31)) { std::string e; L.apply("PTY", std::to_string(st.pty), e); }
    if (ImGui::Checkbox(tr("Traffic programme (TP)"), &st.tp)) { std::string e; L.apply("TP", st.tp ? "1" : "0", e); }
    ImGui::SameLine();
    if (ImGui::Checkbox(tr("Traffic announcement (TA)"), &st.ta)) { std::string e; L.apply("TA", st.ta ? "1" : "0", e); }
    if (ImGui::Checkbox(tr("Music (not speech)"), &st.music)) { std::string e; L.apply("MS", st.music ? "M" : "S", e); }
    ImGui::SameLine();
    if (ImGui::Checkbox(tr("Send the clock time"), &st.ct)) { std::string e; L.apply("CT", st.ct ? "1" : "0", e); }
    static int port = 9101;
    static bool on = false;
    static char tok[64] = {}, wfile[512] = {};
    static std::string msg;
    ImGui::SetNextItemWidth(100 * gUi);
    ImGui::InputInt(tr("Command port (UDP and TCP)"), &port, 0, 0);
    ImGui::InputText(tr("Token (optional on this computer)"), tok, sizeof tok);
    if (ImGui::Checkbox(tr("Listen for RDS commands (PS=NAME, RT=text, PI=4A21 ...)"), &on)) {
        std::string e;
        if (!L.listen(on ? port : 0, false, tok, e)) { on = false; msg = e; } else msg.clear();
    }
    if (!msg.empty()) ImGui::TextColored(kRed, "%s", msg.c_str());
    ImGui::TextDisabled("%s", tr("This computer only. For other computers use the headless server or the remote API (it has the token)."));
    if (ImGui::InputText(tr("Radio text from a file (first line, for a now-playing script)"), wfile, sizeof wfile)) L.watchFile(wfile);
}

void dabServices(TxUi& s) {
    const auto it = s.pv.find("dab.n");
    const int k = std::max(1, std::min(4, it == s.pv.end() ? 1 : (int)it->second));   // the Services row above sets how many
    s.nsvc = k;
    for (int i = 0; i < k; i++) {
        char lb[40]; snprintf(lb, sizeof lb, "%s %d", tr("Service"), i + 1);
        ImGui::SetNextItemWidth(220 * gUi);
        ImGui::InputText(lb, s.svc[i], sizeof s.svc[i]);
    }
    ImGui::TextDisabled("%s", tr("Each service has its own sound, coding and bit rate below. \"Audio input\" is the microphone or file chosen above."));
}

// the rows the mode draws with its own widget (tx_params.h custom rows)
// DRM xHE-AAC: is exhale there, and the one-click way to get it (it is never shipped: docs/CODECS.md)
static void drmXheRow() {
    const dect2::XheEncoderStatus st = dect2::xheEncoderStatus();
    if (st.live()) ImGui::TextColored(pal::okGreen(), tr("exhale library found: live sound and files (%s)"), st.lib.c_str());
    else if (!st.exe.empty()) {
        ImGui::TextColored(pal::okGreen(), tr("exhale program found: sound files (%s)"), st.exe.c_str());
        ImGui::TextDisabled(tr("The microphone needs the exhale library (exhaleLib); until then it is sent as AAC."));
    } else {
        ImGui::TextColored(pal::warnAmber(), tr("exhale is not installed: DRM sends AAC until you get it."));
        helpHint(N_("How to add exhale"), N_("1. Get exhale (free, open source). 2. Put exhale (exhale.exe on Windows) or its library in the codecs folder. 3. Press Look again."));
    }
    for (const auto& f : st.failed) ImGui::TextColored(pal::warnAmber(), "%s", f.c_str());
    if (ImGui::Button(tr("Get exhale"))) dect2::openUrl(dect2::xheEncoderGetUrl());
    ImGui::SameLine();
    const auto folders = dect2::codecFolderList();
    if (!folders.empty()) {
        if (ImGui::Button(tr("Open codecs folder"))) {
            std::error_code ec;
            std::filesystem::create_directories(std::filesystem::u8path(folders.back()), ec);
            dect2::openUrl(folders.back());
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", folders.back().c_str());
        ImGui::SameLine();
    }
    if (ImGui::Button(tr("Look again"))) dect2::xheEncoderRescan();
}

// HD Radio: is the user's HDC encoder there (it is never shipped: docs/CODECS.md)
static void hdcEncoderRow() {
    std::string path, problem;
    if (dect2::hdr::hdcEncoderAvailable(&path, &problem)) { ImGui::TextColored(pal::okGreen(), "%s (%s)", tr("HDC encoder found: the digital programmes carry your sound"), path.c_str()); return; }
    if (!problem.empty()) ImGui::TextColored(pal::warnAmber(), "%s: %s (%s)", tr("HDC encoder not usable"), problem.c_str(), path.c_str());
    else ImGui::TextColored(pal::warnAmber(), "%s", tr("No HDC encoder: only the analog signal carries your sound."));
    if (ImGui::Button(tr("How to add it"))) dect2::openUrl("https://github.com/adswill/OnAir-SDR/blob/main/docs/CODECS.md");
    ImGui::SameLine();
    const auto folders = dect2::codecFolderList();
    if (!folders.empty()) {
        if (ImGui::Button(tr("Open codecs folder"))) {
            std::error_code ec;
            std::filesystem::create_directories(std::filesystem::u8path(folders.back()), ec);
            dect2::openUrl(folders.back());
        }
        ImGui::SameLine();
    }
    if (ImGui::Button(tr("Look again"))) dect2::hdr::hdcEncoderRescan();
}

void customRow(TxUi& s, const TxModeSpec& mode, const PDef& d, bool running) {
    const std::string k = d.key, id = mode.id ? mode.id : "";
    if (k == "audio.source") audioSourceRow(s, running);
    else if (k == "drm.xhe") drmXheRow();
    else if (k == "hdr.enc") hdcEncoderRow();
    else if (k == "analog.voice") {
        const char* lab = std::string(s.subId) == "am" ? tr("Send the microphone or a file as AM, instead of the test signal")
                        : id == "general" ? tr("Send the microphone or a file with the generator's modulation, instead of the test signal")
                        : txPayloadKind(id) == TxPayloadKind::VoiceDigital ? tr("Send analog NFM of the audio instead of the digital test pattern")
                        : tr("Send analog NFM of the microphone or a file instead of the test scene");
        ImGui::Checkbox(lab, &s.analogVoice);
    } else if (k == "voice.note") {
        const std::string note = txVocoderNote(mode);
        if (!note.empty()) banner(Note::Info, tr(note.c_str()));
        if (id == "dmr") banner(Note::Info, tr("Your DMR ID and callsign go on the air. Voice bits are a test pattern (OnAir SDR cannot encode AMBE+2). Not tested on air against a real repeater."));
    } else if (k == "dmr.slotSync") dmrSlotSyncRow(s);
    else if (k == "tv.mux") { tvExtras(s, mode, running); muxIdentity(s); }
    else if (k == "atv.picture") atvPicture(s);
    else if (k == "atv.sound") {
        const TxRequest rq = makeReq(s, mode, false);
        // narrow band TV: the Sound row plays on the sound carrier; with the carrier off there is nothing to pick
        if (id == "hamtv" && rq.o("hamtv.signal", 0) > 1.5 && rq.o("hamtv.nbSound", 0) < 0.5) ImGui::TextDisabled("%s", tr("Sound: turn on the Sound carrier below to send sound with the picture."));
        else atvSound(s, running);
    }
    else if (k == "dab.services") dabServices(s);
    else if (k == "bfm.live") liveRds(running);
    else if (k == "qo100.path") {
        const char* paths[] = {tr("SSB (microphone)"), tr("DATV (DVB-S/S2 file)")};
        ImGui::SetNextItemWidth(220 * gUi);
        if (ImGui::BeginCombo(tr("QO-100 path"), paths[s.variant == 1 ? 1 : 0])) {
            if (ImGui::Selectable(paths[0], s.variant != 1)) s.variant = 0;
            if (ImGui::Selectable(paths[1], s.variant == 1)) s.variant = 1;
            ImGui::EndCombo();
        }
    } else if (k == "mesh.node") meshTxPanel(s, running);
    else if (k == "kaal.panel") kaalPanel(s, running);
    else if (k == "kait.panel") kaitPanel(s, running);
    else if (k == "kavb.panel") kavbPanel(s, running);
    else if (k == "kapp.panel") kappPanel(s, running);
    else if (k == "kaft.panel") kaftPanel(s, running);
    else if (k == "kaws.panel") kawsPanel(s, running);
    else if (k == "winlink.session") ImGui::TextDisabled("%s", tr("The Winlink screen fills this transmission with its session's frames. From here: one test frame."));
    else if (k == "video.rate") { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr(d.help)); ImGui::PopTextWrapPos(); }   // #869: FPV and MAC need a wide radio
    // scene.options is drawn by stepSettings (it needs the receiver's own options widget)
}

// What to send: the Simple rows of the mode's table, then the notes that belong to the mode (never a block)
void payloadPanel(TxUi& s, const TxModeSpec& mode, bool running) {
    loadPayloadPrefs(s);
    const std::string id = mode.id ? mode.id : "";
    typo::separatorText(tr("What to send"));
    if (id != "paint") simpleRows(s, mode, running);
    else {   // RF painting draws its own rows, as a strip above its editor (tx_paint_ui.cpp): only their values are made ready here
        if (s.pvMode != s.modeId) paramsEnter(s, mode);
        paramsFor(s, mode);
    }
    const TxPayloadKind k = txPayloadKind(id);
    if (id == "sstv") sstvEditorPanel(s, running);
    if (id == "paint") {
        // Its lines wrap by the width, so its height follows the width; and the width changes by a scrollbar when the height makes this
        // pane scroll: at some window sizes the two chased each other and the pane shook. So the panel is always as wide as with the
        // scrollbar there.
        const float w = ImGui::GetContentRegionAvail().x - (ImGui::GetScrollMaxY() > 0 ? 0.f : ImGui::GetStyle().ScrollbarSize);
        if (ImGui::BeginChild("##paintall", ImVec2(std::max(100.f * gUi, w), 0), ImGuiChildFlags_AutoResizeY)) paintPanel(s, running);
        ImGui::EndChild();
    }
    if (id == "hell") hellFontRow();
    if (id == "cp16") cp16FontRow();
    if (id == "atsc3") ImGui::TextDisabled("%s", tr("ATSC 3.0 encodes your picture or video file with its sound into the programme (up to 64 s of it go round)."));
    if (id == "cdr") ImGui::TextDisabled("%s", tr("This generator sends its built-in demo programme: there is nothing to type."));
    if (id == "tetra") ImGui::TextDisabled("%s", tr("TETRA sends the downlink test pattern: there is nothing to type."));
    if (id == "marine" && std::string(s.subId) == "wefax") ImGui::TextDisabled("%s", tr("The weather fax sends its test chart (a custom image is not wired)."));
    if (k == TxPayloadKind::Ais || k == TxPayloadKind::AdsB) {
        ImGui::PushStyleColor(ImGuiCol_Text, kRed);
        ImGui::TextWrapped("%s", k == TxPayloadKind::Ais
            ? tr("Warning: AIS simulates vessels. Send it only into a dummy load or a shielded setup, never to an antenna: false ships can confuse real receivers, which is a safety risk and illegal in most places.")
            : tr("Warning: ADS-B simulates aircraft. Send it only into a dummy load or a shielded setup, never to an antenna."));
        ImGui::PopStyleColor();
    }
    if (k == TxPayloadKind::LoraAprs) {
        const TxRequest r = makeReq(s, mode, false);   // the packet and the LoRa settings, as the transmission gets them
        const std::string tnc2 = txLoraAprsTnc2(r);
        const TxLoraAprsRadio lr = txLoraAprsRadio(r);
        if (tnc2.empty()) ImGui::TextDisabled("%s", tr("No callsign: the demo LoRa APRS stations are sent (EU settings)."));
        else ImGui::TextDisabled("%s: %s", tr("Sent"), tnc2.c_str());
        ImGui::TextDisabled(tr("SF%d, %.1f kHz, 4/%d, %s %d, %s 0x%02X, CRC %s"), lr.sf, lr.bwHz / 1e3, lr.cr, tr("preamble"), lr.preamble, tr("sync word"), lr.syncWord,
                            lr.crc ? tr("on") : tr("off"));
        if (lr.mhz > 0 && std::fabs(s.freqMhz - lr.mhz) > 1e-6) {
            std::string mhz = std::to_string(lr.mhz);   // "433.775000": four decimals, as the presets are written
            mhz.resize(std::min(mhz.size(), mhz.find('.') + 5));
            const std::string b = std::string(tr("Tune to")) + " " + mhz + " MHz";
            ImGui::BeginDisabled(running);
            if (ImGui::SmallButton(b.c_str())) { s.freqMhz = lr.mhz; s.linkRx = false; }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("The frequency of the chosen LoRa APRS preset; the transmitter is on another one."));
        }
    }
    if (const double w = txNarrowTvWidthHz(makeReq(s, mode, false)); w > 0) ImGui::TextDisabled(tr("Width on the air: about %.0f kHz"), w / 1e3);
    if (const TxRequest rq = makeReq(s, mode, false); txNarrowTvSoundWidthHz(rq) > 0)
        ImGui::TextDisabled(tr("Sound carrier: %+.1f kHz from the picture, about %.0f kHz wide"), txNarrowTvSoundOffsetHz(rq) / 1e3, txNarrowTvSoundWidthHz(rq) / 1e3);
    for (const std::string& w : txParamWarnings(mode, makeReq(s, mode, false))) banner(Note::Warn, tr(w.c_str()));
}

} // namespace txui
