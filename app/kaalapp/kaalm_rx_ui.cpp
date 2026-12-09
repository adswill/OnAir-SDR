// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "kaalm_rx_ui.h"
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
#include <thread>

namespace kaalapp {

namespace {

struct Ui {
    gfx::Backend* backend = nullptr;
    std::unique_ptr<gfx::Image> pic;
    int picW = 0, picH = 0;
    uint64_t picSeq = ~0ull;
    int picIndex = 0;
    int shownStation = 0;
    float volume = 0.8f;
    bool muted = false;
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
        SlotInput a; a.pcm = tone(440); a.name = "Alpha FM"; a.callsign = "ALPHA";
        SlotInput b; b.pcm = tone(660); b.name = "Beta Radio"; b.callsign = "BETA";
        g.setSlot(0, a); g.setSlot(1, b);
        StationMetadata md;
        md.stationName = "Alpha FM"; md.callsign = "ALPHA"; md.nowPlaying = "Test Tone - A440";
        md.country = "LT"; md.language = "lt";
        md.bio = "A synthetic station for checking the layout of the receive panel: the text is long enough to need the scroll bar, so a listener can read all of it.";
        g.setMetadata(md);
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
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImFont* big = kaalapp::bigFont();
    ImGui::BeginChild("##onair", ImVec2(0, 0), ImGuiChildFlags_Borders);
    if (v.kind == AutoKind::Searching) {
        ImGui::TextDisabled("%s", v.status.empty() ? "Searching..." : v.status.c_str());
        ImGui::TextDisabled("Tune to a station. The receiver finds out by itself what is on air.");
        ImGui::EndChild();
        return;
    }
    if (v.stations.size() > 1 && ImGui::BeginTabBar("##stn")) {
        for (size_t i = 0; i < v.stations.size(); i++) {
            char t[96];
            std::snprintf(t, sizeof t, "Station %d", (int)i + 1);
            if (ImGui::BeginTabItem(t, nullptr, (int)i == v.selected && u.shownStation != (int)i ? ImGuiTabItemFlags_SetSelected : 0)) {
                if (u.shownStation != (int)i) { u.shownStation = (int)i; out.pickStation = (int)i; }
                ImGui::EndTabItem();
            }
            if (ImGui::IsItemHovered() && !v.stations[i].name.empty()) ImGui::SetTooltip("%s", v.stations[i].name.c_str());
        }
        ImGui::EndTabBar();
    }
    // picture
    if (v.pictureSeq != u.picSeq) {
        u.picSeq = v.pictureSeq;
        u.picIndex = std::min(u.picIndex, std::max(0, (int)v.pictures.size() - 1));
        if (!v.pictures.empty()) uploadPicture(v.pictures[(size_t)u.picIndex]); else setPicture(nullptr, 0, 0);
    }
    const float side = 130.f;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    if (u.pic) {
        const float s = std::min(side / (float)u.picW, side / (float)u.picH);
        ImGui::Image(u.pic->texture(), ImVec2((float)u.picW * s, (float)u.picH * s));
    } else {
        dl->AddRectFilled(p, ImVec2(p.x + side, p.y + side), ImGui::GetColorU32(ImGuiCol_FrameBg), 6.f);
        const char* t = "No picture";
        const ImVec2 ts = ImGui::CalcTextSize(t);
        dl->AddText(ImVec2(p.x + (side - ts.x) * 0.5f, p.y + (side - ts.y) * 0.5f), ImGui::GetColorU32(ImGuiCol_TextDisabled), t);
        ImGui::Dummy(ImVec2(side, side));
    }
    ImGui::SameLine(0, 14);
    ImGui::BeginGroup();
    const std::string name = !v.stationName.empty() ? v.stationName : !v.callsign.empty() ? v.callsign : "On air";
    if (big) ImGui::PushFont(big, 24.f);
    ImGui::TextUnformatted(name.c_str());
    if (big) ImGui::PopFont();
    if (!v.callsign.empty() && v.callsign != name) ImGui::TextDisabled("%s", v.callsign.c_str());
    if (!v.nowPlaying.empty()) ImGui::Text("Now playing: %s", v.nowPlaying.c_str());
    if (!v.country.empty() || !v.language.empty()) ImGui::TextDisabled("%s", (v.country + (v.country.empty() || v.language.empty() ? "" : " / ") + v.language).c_str());
    if (!v.status.empty()) ImGui::TextDisabled("%s", v.status.c_str());
    if (!v.quality.empty()) { ImGui::TextUnformatted(v.quality.c_str()); if (ImGui::IsItemHovered() && !v.profileText.empty()) ImGui::SetTooltip("%s", v.profileText.c_str()); }
    ImGui::SameLine(0, 14);
    ImGui::ProgressBar(v.signal, ImVec2(110, ImGui::GetTextLineHeight()), "");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Signal %.0f dB", (double)v.snrDb);
    ImGui::SameLine(); ImGui::TextDisabled("Signal");
    if (!v.bio.empty()) {
        ImGui::BeginChild("##bio", ImVec2(0, 52), ImGuiChildFlags_Borders);
        ImGui::PushTextWrapPos(0);
        ImGui::TextUnformatted(v.bio.c_str());
        ImGui::PopTextWrapPos();
        ImGui::EndChild();
    }
    ImGui::EndGroup();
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
