// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "kaalm_rx_ui.h"
#include "guide_ui.h"
#include "app_state.h"
#include "auto_rx.h"
#include "kaal_style.h"
#include "kaalm_rx.h"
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
    int want = -1, applied = -1;   // the tab the user asked for (until the receiver reports it as playing), the tab last forced open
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

// ---- the demo: a synthetic 2x24 broadcast with metadata and a picture, fed in a loop by a thread (screenshots, no radio) ----
struct Demo {
    std::unique_ptr<AutoReceiver> rx;
    std::thread th;
    std::atomic<bool> run{true};
    ~Demo() { run = false; if (th.joinable()) th.join(); }
};

void jpegBytes(void* ctx, void* data, int size) {
    auto* v = static_cast<std::vector<uint8_t>*>(ctx);
    v->insert(v->end(), (uint8_t*)data, (uint8_t*)data + size);
}

}  // namespace

void kaalmRxSetBackend(gfx::Backend* b) { U().backend = b; }

AutoReceiver* kaalmRxDemo() {
    static std::unique_ptr<Demo> d;
    if (!std::getenv("ONAIR_KAALM_DEMO")) return nullptr;
    if (d) return d->rx.get();
    d = std::make_unique<Demo>();
    d->rx = std::make_unique<AutoReceiver>();
    d->rx->setSilent(true);
    d->rx->configure(48000);
    if (const char* sl = std::getenv("ONAIR_KAALM_DEMO_SLOT")) d->rx->setPlaySlot(std::atoi(sl));   // developer: open on slot N
    Demo* dp = d.get();
    d->th = std::thread([dp] {
        using namespace dect2::kaalm;
        const double sec = 6 * 2.4;
        auto tone = [&](double hz) {
            std::vector<float> x((size_t)(sec * 48000) * 2);
            for (size_t i = 0; i < x.size() / 2; i++) {
                const float v = (float)(0.3 * std::sin(2 * M_PI * hz * (double)i / 48000.0));
                x[2 * i] = v; x[2 * i + 1] = v * 0.9f;
            }
            return x;
        };
        Generator g;
        g.setProfile(ProfileId::Layered2x24);
        SlotInput a; a.pcm = tone(440); a.name = "Thunderstruck"; a.callsign = "ALPHA";
        SlotInput b; b.pcm = tone(660); b.name = "Blue Monday"; b.callsign = "BETA";
        g.setSlot(0, a); g.setSlot(1, b);
        StationMetadata md;
        md.stationName = "Adstation"; md.callsign = "KRIS"; md.nowPlaying = "AC/DC - Thunderstruck";
        md.country = "LT"; md.language = "lt";
        md.bio = "A synthetic station for checking the layout of the receive panel: the text is long enough to need the scroll bar, so a listener can read all of it.";
        g.setMetadata(md);
        StationMetadata mb = md;
        mb.stationName = "Second Wave"; mb.callsign = "WAVE"; mb.nowPlaying = "Joy Division - Blue Monday"; mb.country = "GB"; mb.language = "en";
        mb.bio = "The second station of the pair, with its own name, callsign, song and description.";
        g.setSlotMetadata(1, mb);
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
    return d->rx.get();
}

void setPicture(const unsigned char* rgba, int w, int h) {
    Ui& u = U();
    if (!rgba || w <= 0 || h <= 0 || !u.backend) { u.pic.reset(); u.picW = u.picH = 0; return; }
    if (!u.pic || u.picW != w || u.picH != h) { u.pic.reset(u.backend->createImage(w, h, 0xff000000u)); u.picW = w; u.picH = h; }
    if (u.pic) u.pic->update(0, 0, w, h, reinterpret_cast<const uint32_t*>(rgba));
}


void drawOnAir(const AutoView& v, OnAirIO& io, OnAirOut& out) {
    Ui& u = U();
    ImFont* big = kaalapp::bigFont();
    ImGui::BeginChild("##onair", ImVec2(0, 0), ImGuiChildFlags_Borders);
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
    if (u.want >= 0 && u.want == v.selected) u.want = -1;
    if (v.stations.size() > 1 && ImGui::BeginTabBar("##stn")) {
        const int target = u.want >= 0 ? u.want : v.selected;   // one place: the receiver's playing slot, or what was just clicked
        for (size_t i = 0; i < v.stations.size(); i++) {
            const AutoStationTab& st = v.stations[i];
            const std::string nm = st.name.empty() ? "Station " + std::to_string(i + 1) : st.name;
            char t[200];
            std::snprintf(t, sizeof t, "      %s%s###stn%d", nm.c_str(), (int)i == v.selected ? "   (Listening)" : "", (int)i);
            const bool open = ImGui::BeginTabItem(t, nullptr, (int)i == target && u.applied != target ? ImGuiTabItemFlags_SetSelected : 0);
            if (ImGui::IsItemClicked() && (int)i != target) { u.want = (int)i; out.pickStation = (int)i; }
            if (open) ImGui::EndTabItem();
            const ImVec2 r0 = ImGui::GetItemRectMin(), r1 = ImGui::GetItemRectMax();
            dl->AddCircleFilled(ImVec2(r0.x + 14, (r0.y + r1.y) * 0.5f), 5.f, ImGui::GetColorU32(st.live ? ImGuiCol_PlotHistogram : ImGuiCol_TextDisabled));
        }
        u.applied = target;
        ImGui::EndTabBar();
    }
    // picture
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
    if (!v.status.empty()) ImGui::TextDisabled("%s", v.status.c_str());
    ImGui::TextDisabled("Now playing:");
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + colW);
    if (big) ImGui::PushFont(big, 20.f);
    if (now.empty()) ImGui::TextDisabled("(nothing sent yet)"); else ImGui::TextWrapped("%s", now.c_str());
    if (big) ImGui::PopFont();
    ImGui::PopTextWrapPos();
    if (!v.quality.empty()) { ImGui::TextUnformatted(v.quality.c_str()); ImGui::SameLine(0, 14); }
    ImGui::ProgressBar(v.signal, ImVec2(110, ImGui::GetTextLineHeight()), "");
    ImGui::SameLine();
    if (v.needDb > 0) ImGui::TextDisabled("needs ~%.0f dB / you have %.0f dB", v.needDb, (double)v.snrDb);
    else ImGui::TextDisabled("Signal %.0f dB", (double)v.snrDb);
    if (!v.profileText.empty()) { ImGui::SameLine(0, 14); ImGui::TextDisabled("%s", v.profileText.c_str()); }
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
        ImGui::TextDisabled("%s", u.played[i].first.c_str());
        ImGui::SameLine(0, 8);
        ImGui::TextUnformatted(u.played[i].second.c_str());
    }
    ImGui::EndChild();
    ImGui::EndGroup();
    drawGuide(v.guide);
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
