// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "slot_ui.h"
#include "file_dialog.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>

namespace kaalapp {

namespace {

constexpr ImVec4 kWarn(1.f, 0.55f, 0.4f, 1.f);

bool inputText(const char* label, std::string& v, size_t maxChars, float width, ImGuiInputTextFlags flags = 0) {
    char b[600];
    snprintf(b, sizeof b, "%s", v.c_str());
    ImGui::SetNextItemWidth(width);
    if (!ImGui::InputText(label, b, std::min(sizeof b, maxChars + 1), flags)) return false;
    v = b;
    return true;
}

std::string clock(double sec) {
    if (sec < 0) sec = 0;
    char b[32];
    snprintf(b, sizeof b, "%d:%02d", (int)sec / 60, (int)sec % 60);
    return b;
}

// which listed files are missing, looked up once a second and after every change of the list
struct MissingCache {
    std::vector<char> gone;
    double at = -10;
    size_t size = 0;
    void refresh(const std::vector<std::string>& t, bool force) {
        const double now = ImGui::GetTime();
        if (!force && now - at < 1.0 && size == t.size()) return;
        gone.assign(t.size(), 0);
        for (size_t i = 0; i < t.size(); i++) gone[i] = !trackExists(t[i]);
        at = now; size = t.size();
    }
};

void addTracks(SlotConfig& c, const std::vector<std::string>& add) {
    for (const auto& p : add) if (c.tracks.size() < kMaxTracks) c.tracks.push_back(p);
}

}  // namespace

// idx keys the per-box state (selection, missing-file cache, note): 0 the song list of the voice and data mode, 2 and 3 the stations A and B.
void drawStationFields(SlotConfig& c, int idx) {
    ImGui::PushID(idx);
    inputText("Station name", c.serviceName, kServiceNameMax, 190);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Up to %zu characters. Shown on the receiver.", kServiceNameMax);
    ImGui::SameLine(0, 24);
    inputText("Callsign", c.callsign, kSlotCallsignMax, 130, ImGuiInputTextFlags_CharsUppercase);
    ImGui::PopID();
}

// live: the status of the playing song list of this box, or null when it is not playing. listFiles: also show Clear / Load list / Save list.
void drawSongs(SlotConfig& c, int idx, const PlaylistStatus* live, bool listFiles, float rows) {
    static MissingCache cache[16];   // idx 0..1 the KAAL slots, 2.. the Transmit page stations
    static int sel[16] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
    static std::string note[16];
    bool changed = false;
    ImGui::PushID(idx);

    if (ImGui::Button("Add songs...")) { addTracks(c, pickAudioFiles()); changed = true; }
    ImGui::SameLine(); if (ImGui::Button("Add folder...")) { const std::string d = pickFolder(); if (!d.empty()) { addTracks(c, listAudioFolder(d)); changed = true; } }
    if (listFiles) {
        ImGui::SameLine(0, 24);
        ImGui::BeginDisabled(c.tracks.empty());
        if (ImGui::Button("Clear list")) { c.tracks.clear(); sel[idx] = -1; changed = true; }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Open list...")) {
            const std::string f = pickPlaylistToOpen();
            std::vector<std::string> t;
            std::string err;
            if (!f.empty()) { if (loadM3u8File(f, t, err)) { addTracks(c, t); note[idx] = "added " + std::to_string(t.size()) + " songs"; changed = true; } else note[idx] = err; }
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(c.tracks.empty());
        if (ImGui::Button("Save list...")) {
            const std::string f = pickPlaylistToSave();
            std::string err;
            if (!f.empty()) note[idx] = saveM3u8File(f, c.tracks, err) ? "saved" : err;
        }
        ImGui::EndDisabled();
    }

    cache[idx].refresh(c.tracks, changed);
    int moveUp = -1, moveDown = -1, remove = -1;
    const PlaylistStatus st = live ? *live : PlaylistStatus();
    if (ImGui::BeginTable("songs", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersOuter | ImGuiTableFlags_SizingFixedFit, ImVec2(0, ImGui::GetFrameHeightWithSpacing() * rows))) {
        ImGui::TableSetupColumn("##now", ImGuiTableColumnFlags_WidthFixed, 22);
        ImGui::TableSetupColumn("##song", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("##edit", ImGuiTableColumnFlags_WidthFixed, 150);
        for (int i = 0; i < (int)c.tracks.size(); i++) {
            const bool gone = i < (int)cache[idx].gone.size() && cache[idx].gone[(size_t)i];
            const bool now = live && st.cur.index == i;
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(now ? ">" : "");
            ImGui::TableSetColumnIndex(1);
            if (gone) ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
            ImGui::PushID(i);
            const std::string label = fileStem(c.tracks[(size_t)i]) + (gone ? "  (file not found)" : "");
            if (ImGui::Selectable(label.c_str(), sel[idx] == i)) sel[idx] = i;
            if (gone) ImGui::PopStyleColor();
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", c.tracks[(size_t)i].c_str());
            if (sel[idx] == i) {
                ImGui::TableSetColumnIndex(2);
                if (ImGui::SmallButton("Up") && i > 0) moveUp = i;
                ImGui::SameLine(); if (ImGui::SmallButton("Down") && i + 1 < (int)c.tracks.size()) moveDown = i;
                ImGui::SameLine(); if (ImGui::SmallButton("Remove")) remove = i;
            }
            ImGui::PopID();
        }
        if (c.tracks.empty()) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(1); ImGui::TextDisabled("No songs yet. Press Add songs... or Add folder..."); }
        ImGui::EndTable();
    }
    if (moveUp > 0) { std::swap(c.tracks[(size_t)moveUp], c.tracks[(size_t)moveUp - 1]); sel[idx] = moveUp - 1; }
    if (moveDown >= 0) { std::swap(c.tracks[(size_t)moveDown], c.tracks[(size_t)moveDown + 1]); sel[idx] = moveDown + 1; }
    if (remove >= 0) { c.tracks.erase(c.tracks.begin() + remove); sel[idx] = -1; }
    if (moveUp > 0 || moveDown >= 0 || remove >= 0) cache[idx].refresh(c.tracks, true);

    ImGui::Checkbox("Shuffle", &c.shuffle);
    ImGui::SameLine();
    bool rep = c.repeat != RepeatMode::Once;
    if (ImGui::Checkbox("Repeat", &rep)) c.repeat = rep ? RepeatMode::List : RepeatMode::Once;
    ImGui::SameLine();
    const size_t miss = (size_t)std::count(cache[idx].gone.begin(), cache[idx].gone.end(), (char)1);
    ImGui::TextDisabled("%zu songs", c.tracks.size());
    if (miss) { ImGui::SameLine(); ImGui::TextColored(kWarn, "%zu not found (skipped)", miss); }
    if (!note[idx].empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", note[idx].c_str()); }
    ImGui::PopID();
}

void drawSlotEditor(AppState& s) {
    const PlaylistStatus st = s.tx.playlistStatus();
    const bool live = s.tx.playlistActive();
    drawSongs(s.settings.slots[0], 0, live ? &st : nullptr, true, 5.f);
}

void drawStation(SlotConfig& c, int idx, const PlaylistStatus* live, float songRows) {
    drawStationFields(c, 2 + idx);
    drawSongs(c, 2 + idx, live, false, songRows);
}

void drawSlotTransport(AppState& s) {
    SlotConfig& c = s.settings.slots[0];
    const bool live = s.tx.playlistActive();
    if (!live) { c.nowPlaying.clear(); return; }
    const PlaylistStatus st = s.tx.playlistStatus();
    c.nowPlaying = nowPlayingFor(st.cur.path, st.cur.title);   // follows the track on screen; the beacon text is set by the transmit thread
    if (ImGui::Button("Previous")) s.tx.previous();
    ImGui::SameLine();
    if (ImGui::Button("Skip")) s.tx.skip();
    ImGui::SameLine();
    if (st.finished) { ImGui::TextUnformatted("the list is finished"); return; }
    ImGui::Text("%s   %s / %s", st.cur.label.c_str(), clock(st.elapsed).c_str(), st.cur.seconds > 0 ? clock(st.cur.seconds).c_str() : "--:--");
    ImGui::TextDisabled("next: %s", st.next.index >= 0 ? st.next.label.c_str() : "(end of list)");
}

}  // namespace kaalapp
