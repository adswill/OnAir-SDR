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

// idx keys the per-box state (selection, missing-file cache, note): 0..1 the old KAAL slots, 2..3 the KAAL-M slots. live: the status of the playing
// song list of this box, or null when it is not playing.
void drawSlot(SlotConfig& c, int idx, const PlaylistStatus* live) {
    static MissingCache cache[2 * kSlotCount];
    static int sel[2 * kSlotCount] = {-1, -1, -1, -1};
    static std::string note[2 * kSlotCount];
    bool changed = false;
    ImGui::PushID(idx);

    inputText("Service name", c.serviceName, kServiceNameMax, 170);
    ImGui::SameLine(); ImGui::Checkbox("Use the file name", &c.useFileName);
    inputText("Callsign", c.callsign, kSlotCallsignMax, 170, ImGuiInputTextFlags_CharsUppercase);
    {   // the now-playing text follows the track: shown, not typed
        std::string np = c.nowPlaying.empty() ? "-" : c.nowPlaying;
        char b[100];
        snprintf(b, sizeof b, "%s", np.c_str());
        ImGui::SetNextItemWidth(420);
        ImGui::InputText("Now playing", b, sizeof b, ImGuiInputTextFlags_ReadOnly);
    }
    ImGui::Spacing();

    if (ImGui::Button("Add files...")) { addTracks(c, pickAudioFiles()); changed = true; }
    ImGui::SameLine(); if (ImGui::Button("Add folder...")) { const std::string d = pickFolder(); if (!d.empty()) { addTracks(c, listAudioFolder(d)); changed = true; } }
    ImGui::SameLine();
    const bool has = sel[idx] >= 0 && sel[idx] < (int)c.tracks.size();
    ImGui::BeginDisabled(!has || sel[idx] == 0);
    if (ImGui::Button("Up")) { std::swap(c.tracks[(size_t)sel[idx]], c.tracks[(size_t)sel[idx] - 1]); sel[idx]--; changed = true; }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!has || sel[idx] + 1 >= (int)c.tracks.size());
    if (ImGui::Button("Down")) { std::swap(c.tracks[(size_t)sel[idx]], c.tracks[(size_t)sel[idx] + 1]); sel[idx]++; changed = true; }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!has);
    if (ImGui::Button("Remove")) { c.tracks.erase(c.tracks.begin() + sel[idx]); sel[idx] = -1; changed = true; }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(c.tracks.empty());
    if (ImGui::Button("Clear")) { c.tracks.clear(); sel[idx] = -1; changed = true; }
    ImGui::EndDisabled();
    ImGui::SameLine(); ImGui::TextDisabled("|"); ImGui::SameLine();
    if (ImGui::Button("Load list...")) {
        const std::string f = pickPlaylistToOpen();
        std::vector<std::string> t;
        std::string err;
        if (!f.empty()) { if (loadM3u8File(f, t, err)) { addTracks(c, t); note[idx] = "loaded " + std::to_string(t.size()) + " entries"; changed = true; } else note[idx] = err; }
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(c.tracks.empty());
    if (ImGui::Button("Save list...")) {
        const std::string f = pickPlaylistToSave();
        std::string err;
        if (!f.empty()) note[idx] = saveM3u8File(f, c.tracks, err) ? "saved" : err;
    }
    ImGui::EndDisabled();

    cache[idx].refresh(c.tracks, changed);
    const PlaylistStatus st = live ? *live : PlaylistStatus();
    const float rows = idx >= 2 ? 4.f : 7.f;   // the KAAL-M boxes share the page with two slots, pictures and the old transmit section
    if (ImGui::BeginTable("songs", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersOuter | ImGuiTableFlags_SizingFixedFit, ImVec2(0, ImGui::GetTextLineHeightWithSpacing() * rows))) {
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 26);
        ImGui::TableSetupColumn("Track", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("State", ImGuiTableColumnFlags_WidthFixed, 80);
        ImGui::TableSetupScrollFreeze(0, 0);
        for (int i = 0; i < (int)c.tracks.size(); i++) {
            const bool gone = i < (int)cache[idx].gone.size() && cache[idx].gone[(size_t)i];
            const bool now = live && st.cur.index == i;
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(now ? ">" : "");
            ImGui::TableSetColumnIndex(1);
            if (gone) ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
            ImGui::PushID(i);
            if (ImGui::Selectable(fileStem(c.tracks[(size_t)i]).c_str(), sel[idx] == i, ImGuiSelectableFlags_SpanAllColumns)) sel[idx] = i;
            ImGui::PopID();
            if (gone) ImGui::PopStyleColor();
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", c.tracks[(size_t)i].c_str());
            ImGui::TableSetColumnIndex(2);
            if (gone) ImGui::TextColored(kWarn, "missing");
            else if (now) ImGui::TextUnformatted("playing");
        }
        if (c.tracks.empty()) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(1); ImGui::TextDisabled("no songs yet: Add files... or Add folder..."); }
        ImGui::EndTable();
    }
    ImGui::Checkbox("Shuffle", &c.shuffle);
    ImGui::SameLine();
    static const char* const kRep[3] = {"Repeat list", "Repeat one", "Play once"};
    int rp = (int)c.repeat;
    ImGui::SetNextItemWidth(140);
    if (ImGui::Combo("##repeat", &rp, kRep, 3)) c.repeat = (RepeatMode)rp;
    ImGui::SameLine();
    const size_t miss = (size_t)std::count(cache[idx].gone.begin(), cache[idx].gone.end(), (char)1);
    ImGui::TextDisabled("%zu songs", c.tracks.size());
    if (miss) { ImGui::SameLine(); ImGui::TextColored(kWarn, "%zu missing (skipped)", miss); }
    if (!note[idx].empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", note[idx].c_str()); }
    ImGui::PopID();
}

}  // namespace

void drawSlotEditor(AppState& s) {
    const PlaylistStatus st = s.tx.playlistStatus();
    const bool live = s.tx.playlistActive();
    ImGui::SeparatorText("Slot A: today's KAAL");
    drawSlot(s.settings.slots[0], 0, live ? &st : nullptr);
    if (kSlotBAvailable) {
        ImGui::SeparatorText("Slot B");
        drawSlot(s.settings.slots[1], 1, nullptr);
    } else {
        ImGui::BeginDisabled();
        ImGui::TextUnformatted("Slot B: switched on when the KAAL-M engine has two slots");
        ImGui::EndDisabled();
    }
}

void drawSlotBox(SlotConfig& c, int idx, const PlaylistStatus* live) { drawSlot(c, 2 + idx, live); }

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
    if (st.finished) { ImGui::TextUnformatted("the list has ended"); return; }
    ImGui::Text("%s   %s / %s", st.cur.label.c_str(), clock(st.elapsed).c_str(), st.cur.seconds > 0 ? clock(st.cur.seconds).c_str() : "--:--");
    ImGui::TextDisabled("next: %s", st.next.index >= 0 ? st.next.label.c_str() : "(end of list)");
}

}  // namespace kaalapp
