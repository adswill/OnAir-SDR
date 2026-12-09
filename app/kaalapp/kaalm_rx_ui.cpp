// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "kaalm_rx_ui.h"
#include "app_state.h"
#include "auto_rx.h"
#include "kaal_style.h"
#include "kaalm_rx.h"
#include "perf_timers.h"
#include "overview_ui.h"
#include "settings.h"
#include "../gfx/gfx.h"
#include "../ui/theme.h"
#include "dect2/kaalm/generator.h"
#include "imgui.h"
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#include "stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <ctime>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace kaalapp {

namespace {

struct Ui {
    gfx::Backend* backend = nullptr;
    std::unique_ptr<gfx::Image> pic;
    int picW = 0, picH = 0;
    uint64_t picSeq = ~0ull;
    int picIndex = 0;
    float volume = 0.8f;
    bool muted = false;
    std::string histKey;                                       // the station the played list belongs to
    std::vector<std::pair<std::string, std::string>> played;   // time, title: the last now-playing titles, newest last
};
Ui& U() { static Ui u; return u; }

void uploadPicture(const KaalmPicture& k) {
    int w = 0, h = 0, n = 0;
    unsigned char* px = stbi_load_from_memory(k.jpeg.data(), (int)k.jpeg.size(), &w, &h, &n, 4);
    if (!px) { setPicture(nullptr, 0, 0); return; }
    setPicture(px, w, h);
    stbi_image_free(px);
}

// ---- the demo: a synthetic two-station broadcast with metadata, a song guide and a picture, fed in a loop by a thread (screenshots, no radio) ----
struct DemoTrack { const char* title; int sec; };
struct DemoStation { const char* name; const char* callsign; const char* country; const char* lang; const char* bio; double hz; int doneSec; std::vector<DemoTrack> tracks; };
struct DemoSignal {
    std::unique_ptr<AutoReceiver> rx;
    std::thread th;
    std::atomic<bool> run{true};
    ~DemoSignal() { run = false; if (th.joinable()) th.join(); }
};
struct Demo {
    std::unique_ptr<DemoSignal> a, b;   // b: a second tuned signal, with ONAIR_KAALM_DEMO=4 (four channels in all)
};

void jpegBytes(void* ctx, void* data, int size) {
    auto* v = static_cast<std::vector<uint8_t>*>(ctx);
    v->insert(v->end(), (uint8_t*)data, (uint8_t*)data + size);
}

std::unique_ptr<DemoSignal> startDemoSignal(dect2::kaalm::ProfileId prof, const std::vector<DemoStation>& st, int playSlot) {
    auto d = std::make_unique<DemoSignal>();
    d->rx = std::make_unique<AutoReceiver>();
    d->rx->setSilent(true);
    d->rx->configure(48000);
    if (playSlot >= 0) d->rx->setPlaySlot(playSlot);
    DemoSignal* dp = d.get();
    d->th = std::thread([dp, prof, st] {
        using namespace dect2::kaalm;
        const double sec = 36 * 2.4;   // long enough for the whole song guide to arrive (it is sent slowly) before the loop restarts
        Generator g;
        g.setProfile(prof);
        for (size_t i = 0; i < st.size(); i++) {
            std::vector<float> x((size_t)(sec * 48000) * 2);
            for (size_t k = 0; k < x.size() / 2; k++) {
                const float v = (float)(0.3 * std::sin(2 * M_PI * st[i].hz * (double)k / 48000.0));
                x[2 * k] = v; x[2 * k + 1] = v * 0.9f;
            }
            SlotInput in; in.pcm = std::move(x); in.name = st[i].name; in.callsign = st[i].callsign;
            g.setSlot((int)i, in);
            StationMetadata md;
            md.stationName = st[i].name; md.callsign = st[i].callsign; md.nowPlaying = st[i].tracks.empty() ? "" : st[i].tracks[0].title;
            md.country = st[i].country; md.language = st[i].lang; md.bio = st[i].bio;
            g.setSlotMetadata((int)i, md);
            GuideSchedule gs;
            gs.trackCount = (uint16_t)st[i].tracks.size();
            double start = -(double)st[i].doneSec;   // the first track is already this far along when the render starts
            for (size_t k = 0; k < st[i].tracks.size(); k++) {
                GuideTrack t; t.counter = (uint16_t)(k + 1); t.title = st[i].tracks[k].title; t.durationSec = (uint16_t)st[i].tracks[k].sec; t.startSec = start;
                gs.tracks.push_back(t);
                start += st[i].tracks[k].sec;
            }
            g.setSlotGuide((int)i, gs);
        }
        Picture pic;
        pic.id = 1; pic.title = "Test card";
        {
            std::vector<unsigned char> rgb(128 * 128 * 3);
            for (int y = 0; y < 128; y++)
                for (int x = 0; x < 128; x++) { rgb[(size_t)(y * 128 + x) * 3] = (unsigned char)(x * 2); rgb[(size_t)(y * 128 + x) * 3 + 1] = (unsigned char)(y * 2); rgb[(size_t)(y * 128 + x) * 3 + 2] = 160; }
            stbi_write_jpg_to_func(jpegBytes, &pic.data, 128, 128, 3, rgb.data(), 85);
        }
        g.setPictures({pic});
        const std::vector<dect2::cf32> iq = g.renderBaseband();
        size_t o = 0;
        while (dp->run) {
            const size_t n = std::min<size_t>(4800, iq.size() - o);
            dp->rx->feed(iq.data() + o, n);
            o = (o + n) % iq.size();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });
    return d;
}

std::unique_ptr<Demo> g_demo;
bool g_demoStopped = false;

Demo* demo() {
    std::unique_ptr<Demo>& d = g_demo;
    const char* e = std::getenv("ONAIR_KAALM_DEMO");
    if (!e || g_demoStopped) return nullptr;
    if (d) return d.get();
    d = std::make_unique<Demo>();
    const char* sl = std::getenv("ONAIR_KAALM_DEMO_SLOT");   // developer: open on slot N
    d->a = startDemoSignal(dect2::kaalm::ProfileId::Layered2x24, {
        {"Adstation", "KRIS", "LT", "lt", "A synthetic station for checking the layout of the receive panel: the text is long enough to need the scroll bar, so a listener can read all of it.", 440, 83,
         {{"AC/DC - Thunderstruck", 292}, {"Queen - Don't Stop Me Now", 209}, {"Daft Punk - Digital Love", 301}, {"Pink Floyd - Time", 413}, {"Moby - Porcelain", 241}, {"Radiohead - Nude", 255}}},
        {"Second Wave", "WAVE", "GB", "en", "The second station of the pair, with its own name, callsign, song and description.", 660, 31,
         {{"Joy Division - Blue Monday", 447}, {"New Order - Age of Consent", 316}, {"The Cure - Lovesong", 209}, {"Depeche Mode - Enjoy the Silence", 372}}}},
        sl ? std::atoi(sl) : -1);
    if (std::string(e) == "4")
        d->b = startDemoSignal(dect2::kaalm::ProfileId::Strong2x32, {
            {"Harbour FM", "HRBR", "LT", "lt", "Local news every hour, talk shows in the evening and old records at night.", 523, 152,
             {{"Morning News - Headlines", 330}, {"Kings of Leon - Use Somebody", 231}, {"Weather and Traffic", 120}}},
            {"Night Owl", "OWL", "LV", "en", "", 784, 12,
             {{"Massive Attack - Teardrop", 330}, {"Portishead - Roads", 302}}}},
            -1);
    return d.get();
}

}  // namespace

void kaalmRxSetBackend(gfx::Backend* b) { U().backend = b; }

void kaalmRxDemoStop() {   // before the program exits: the feeding threads must not run while the statics they use are torn down (exit code 139 at exit)
    g_demoStopped = true;
    g_demo.reset();
}

AutoReceiver* kaalmRxDemo() {
    Demo* d = demo();
    return d ? d->a->rx.get() : nullptr;
}

std::vector<StationView> kaalmRxDemoStations() {
    std::vector<StationView> v;
    Demo* d = demo();
    if (!d) return v;
    auto add = [&](const DemoSignal& s, int id, double hz, bool selected) {
        const AutoView av = s.rx->view();
        StationView x;
        x.id = id; x.freqHz = hz; x.bwHz = 20000; x.snrDb = av.snrDb; x.state = av.kind == AutoKind::Searching ? 1 : 2; x.selected = selected;
        x.warm = av.kind != AutoKind::Searching; x.name = av.stationName; x.callsign = av.callsign; x.kind = "Music";
        if (av.kind != AutoKind::Searching) { x.channels = channelTabs(av); x.slot = av.selected; }
        v.push_back(std::move(x));
    };
    add(*d->a, 1, 144.8e6, true);
    if (d->b) add(*d->b, 2, 145.2e6, false);
    return v;
}

void setPicture(const unsigned char* rgba, int w, int h) {
    Ui& u = U();
    if (!rgba || w <= 0 || h <= 0 || !u.backend) { u.pic.reset(); u.picW = u.picH = 0; return; }
    if (!u.pic || u.picW != w || u.picH != h) { u.pic.reset(u.backend->createImage(w, h, 0xff000000u)); u.picW = w; u.picH = h; }
    if (u.pic) u.pic->update(0, 0, w, h, reinterpret_cast<const uint32_t*>(rgba));
}


void drawSignalLine(const AutoView& v, bool on) {
    if (!on && v.kind == AutoKind::Searching) { ImGui::TextDisabled("Not connected."); return; }
    if (v.kind == AutoKind::Searching) {
        ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.f), "%s", v.status.empty() ? "Searching..." : v.status.c_str());
        if (!v.searchNote.empty()) { ImGui::SameLine(0, 12); ImGui::TextDisabled("%s", v.searchNote.c_str()); }
        return;
    }
    ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram), "Locked");
    if (!v.quality.empty()) { ImGui::SameLine(0, 12); ImGui::TextUnformatted(v.quality.c_str()); }
    ImGui::SameLine(0, 12);
    ImGui::ProgressBar(v.signal, ImVec2(110, ImGui::GetTextLineHeight()), "");
    ImGui::SameLine();
    if (v.needDb > 0) ImGui::TextDisabled("Needs about %.0f dB, you have %.0f dB", v.needDb, (double)v.snrDb);
    else ImGui::TextDisabled("Signal %.0f dB", (double)v.snrDb);
    if (!v.status.empty()) { ImGui::SameLine(0, 12); ImGui::TextDisabled("%s", v.status.c_str()); }
}

void drawOnAir(const AutoView& v, OnAirIO& io, OnAirOut& out) {
    Ui& u = U();
    ImFont* big = kaalapp::bigFont();
    ImGui::BeginChild("##onair", ImVec2(0, std::max(ImGui::GetContentRegionAvail().y, 330.f)), ImGuiChildFlags_Borders);   // the page scrolls when the window is too low
    ImDrawList* dl = ImGui::GetWindowDrawList();   // the child's own list
    if (v.kind == AutoKind::Searching) {
        ImGui::TextDisabled("%s", v.status.empty() ? "Searching..." : v.status.c_str());
        if (!v.searchNote.empty()) ImGui::TextDisabled("%s", v.searchNote.c_str());
        ImGui::TextDisabled("Tune to a station. The receiver finds out by itself what is on air.");
        ImGui::EndChild();
        return;
    }
    // what is playing: the carrier's now-playing text, else the title of the slot that is playing
    std::string now = v.nowPlaying;
    if (now.empty() && (size_t)v.selected < v.stations.size()) now = v.stations[(size_t)v.selected].name;
    {
        const std::string key = v.stationName + "|" + v.callsign;
        if (key != u.histKey) { u.histKey = key; u.played.clear(); }
        if (!now.empty() && (u.played.empty() || u.played.back().second != now)) {
            char tm[16]; const std::time_t t = std::time(nullptr); std::tm lt{};
            localtime_r(&t, &lt); std::strftime(tm, sizeof tm, "%H:%M:%S", &lt);
            u.played.emplace_back(tm, now);
            if (u.played.size() > 10) u.played.erase(u.played.begin());
        }
    }
    {   // the slot chooser: Station 1 .. N of the signal you listen to, a dot on the live ones; a click picks the one to listen to
        const std::vector<overview::Row> none;
        const std::vector<overview::Row>& rows = io.rows ? *io.rows : none;
        size_t mine = 0;
        for (const auto& r : rows) if (!r.other) mine++;
        if (mine > 1) {
            ImGui::TextDisabled("Station of this signal:");
            ImGui::SameLine();
            for (size_t i = 0; i < rows.size(); i++) {
                const overview::Row& r = rows[i];
                if (r.other) continue;
                ImGui::PushID((int)i);
                char lab[64];
                std::snprintf(lab, sizeof lab, "%s%s", r.live ? "o  " : "   ", r.name.c_str());
                const ImVec4 ac = ImGui::GetStyleColorVec4(ImGuiCol_PlotHistogram);
                if (r.playing) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(ac.x, ac.y, ac.z, 0.45f));
                if (ImGui::Button(lab)) { out.pickStation = r.slot; out.pickStationId = r.stationId; }
                if (r.playing) ImGui::PopStyleColor();
                ImGui::PopID();
                ImGui::SameLine();
            }
            ImGui::NewLine();
        }
    }
    // picture
    KAAL_PERF("rx on-air picture+text");
    if (v.pictureSeq != u.picSeq) {
        u.picSeq = v.pictureSeq;
        u.picIndex = std::min(u.picIndex, std::max(0, (int)v.pictures.size() - 1));
        if (!v.pictures.empty()) uploadPicture(v.pictures[(size_t)u.picIndex]); else setPicture(nullptr, 0, 0);
    }
    const float side = std::max(96.f, std::min(230.f, ImGui::GetContentRegionAvail().y - 40.f));
    const ImVec2 p = ImGui::GetCursorScreenPos();
    dl->AddRectFilled(p, ImVec2(p.x + side, p.y + side), ImGui::GetColorU32(ImGuiCol_FrameBg), 6.f);
    if (u.pic) {
        const float s = std::min(side / (float)u.picW, side / (float)u.picH);
        const float iw = (float)u.picW * s, ih = (float)u.picH * s;
        ImGui::SetCursorScreenPos(ImVec2(p.x + (side - iw) * 0.5f, p.y + (side - ih) * 0.5f));
        ImGui::Image(u.pic->texture(), ImVec2(iw, ih));
        ImGui::SetCursorScreenPos(p);
        ImGui::Dummy(ImVec2(side, side));
    } else {
        const char* t = "No picture yet";
        const ImVec2 ts = ImGui::CalcTextSize(t);
        dl->AddText(ImVec2(p.x + (side - ts.x) * 0.5f, p.y + side * 0.5f - ts.y), ImGui::GetColorU32(ImGuiCol_TextDisabled), t);
        const char* t2 = "waiting for the station";
        const ImVec2 t2s = ImGui::CalcTextSize(t2);
        dl->AddText(ImVec2(p.x + (side - t2s.x) * 0.5f, p.y + side * 0.5f + 4), ImGui::GetColorU32(ImGuiCol_TextDisabled), t2);
        ImGui::Dummy(ImVec2(side, side));
    }
    ImGui::SameLine(0, 14);
    ImGui::BeginGroup();
    const float colW = std::max(200.f, ImGui::GetContentRegionAvail().x);
    const float top = ImGui::GetCursorScreenPos().y;
    const std::string name = !v.stationName.empty() ? v.stationName : !v.callsign.empty() ? v.callsign : "On air";
    if (big) ImGui::PushFont(big, 24.f);
    ImGui::TextUnformatted(name.c_str());
    if (big) ImGui::PopFont();
    if (!v.callsign.empty() && v.callsign != name) { ImGui::SameLine(0, 12); ImGui::TextDisabled("%s", v.callsign.c_str()); }
    if (!v.country.empty() || !v.language.empty()) {
        ImGui::SameLine(0, 12);
        ImGui::TextDisabled("%s", (v.country + (v.country.empty() || v.language.empty() ? "" : " / ") + v.language).c_str());
    }
    ImGui::TextDisabled("Now playing:");
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + colW);
    if (big) ImGui::PushFont(big, 20.f);
    if (now.empty()) ImGui::TextDisabled("(nothing sent yet)"); else ImGui::TextWrapped("%s", now.c_str());
    if (big) ImGui::PopFont();
    ImGui::PopTextWrapPos();
    const float boxH = std::max(60.f, side - (ImGui::GetCursorScreenPos().y - top) - 8.f);
    const float bioW = std::max(120.f, colW * 0.6f - 4.f);
    ImGui::BeginChild("##bio", ImVec2(bioW, boxH), ImGuiChildFlags_Borders);
    ImGui::TextDisabled("About");
    ImGui::PushTextWrapPos(0);
    if (v.bio.empty()) ImGui::TextDisabled("No description sent."); else ImGui::TextUnformatted(v.bio.c_str());
    ImGui::PopTextWrapPos();
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginChild("##played", ImVec2(0, boxH), ImGuiChildFlags_Borders);
    ImGui::TextDisabled("Played so far");
    for (size_t i = u.played.size(); i-- > 0;) {
        ImGui::TextDisabled("%s", u.played[i].first.c_str());   // the time, then the title on its own wrapped line: nothing is cut off
        ImGui::PushTextWrapPos(0);
        ImGui::TextUnformatted(u.played[i].second.c_str());
        ImGui::PopTextWrapPos();
    }
    ImGui::EndChild();
    ImGui::EndGroup();
    // the progress bar and the up-next list are on the service cards of the right column: not repeated here
    // sound and recording
    ImGui::SetNextItemWidth(160);
    if (ImGui::SliderFloat("Volume", &io.volume, 0.f, 1.f, "%.2f")) out.volumeChanged = true;
    ImGui::SameLine();
    if (ImGui::Checkbox("Mute", &io.muted)) out.mutedChanged = true;
    ImGui::SameLine(0, 16);
    if (ImGui::Checkbox("Record", &io.record)) out.recordChanged = true;
    if (v.recording) { ImGui::SameLine(); ImGui::TextDisabled("%s", v.recordPath.c_str()); }
    ImGui::EndChild();
}

}  // namespace kaalapp
