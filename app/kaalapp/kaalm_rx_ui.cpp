// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "kaalm_rx_ui.h"
#include "app_state.h"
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

ImU32 kBlue() { return ImGui::GetColorU32(pal::accent()); }
ImU32 kGreen() { return ImGui::GetColorU32(pal::okGreen()); }
ImU32 kGrey() { return ImGui::GetColorU32(ImGuiCol_FrameBg); }

struct Ui {
    gfx::Backend* backend = nullptr;
    KaalmRx* rx = nullptr;
    std::unique_ptr<gfx::Image> pic;
    int picW = 0, picH = 0;
    uint64_t picSeq = ~0ull;
    int picIndex = 0;
    float volume = 0.8f;
    bool muted = false;
    int shownSlot = 0;
    std::string recDirSet;
};
Ui& U() { static Ui u; return u; }

void indicator(const char* label, ImU32 col, bool filled) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImGui::AlignTextToFramePadding();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float h = ImGui::GetFrameHeight();
    dl->AddRectFilled(ImVec2(p.x, p.y + h * 0.25f), ImVec2(p.x + 34.f, p.y + h * 0.75f), filled ? col : kGrey(), 3.f);
    ImGui::Dummy(ImVec2(34.f, h));
    ImGui::SameLine(0, 6);
    ImGui::TextUnformatted(label);
}

void field(const char* key, const std::string& val) {
    ImGui::TextDisabled("%s", key);
    ImGui::SameLine(110);
    ImGui::TextUnformatted(val.empty() ? "-" : val.c_str());
}

void uploadPicture(const KaalmPicture& k) {
    int w = 0, h = 0, n = 0;
    unsigned char* px = stbi_load_from_memory(k.jpeg.data(), (int)k.jpeg.size(), &w, &h, &n, 4);
    if (!px) { setPicture(nullptr, 0, 0); return; }
    setPicture(px, w, h);
    stbi_image_free(px);
}

// ---- the demo: a synthetic 2x24 broadcast with metadata and a picture, fed in a loop by a thread (screenshots, no radio) ----
struct Demo {
    std::unique_ptr<KaalmRx> rx;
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
void kaalmRxAttach(KaalmRx* rx) { U().rx = rx; }

KaalmRx* kaalmRxDemo() {
    static std::unique_ptr<Demo> d;
    if (!std::getenv("ONAIR_KAALM_DEMO")) return nullptr;
    if (d) return d->rx.get();
    d = std::make_unique<Demo>();
    d->rx = std::make_unique<KaalmRx>(dect2::kaalm::ProfileId::Layered2x24);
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

double kaalmRxBoxBandwidthHz() {
    if (!U().rx) return 0;
    const double bw = U().rx->view().bandwidthHz;
    return bw >= 18000 ? 20000 : bw >= 9000 ? 10000 : bw >= 4500 ? 5000 : bw > 0 ? 2700 : 0;
}

void setPicture(const unsigned char* rgba, int w, int h) {
    Ui& u = U();
    if (!rgba || w <= 0 || h <= 0 || !u.backend) { u.pic.reset(); u.picW = u.picH = 0; return; }
    if (!u.pic || u.picW != w || u.picH != h) { u.pic.reset(u.backend->createImage(w, h, 0xff000000u)); u.picW = w; u.picH = h; }
    if (u.pic) u.pic->update(0, 0, w, h, reinterpret_cast<const uint32_t*>(rgba));
}

void drawKaalmRx(AppState& a) {
    Ui& u = U();
    if (!u.rx) { ImGui::TextDisabled("KAAL-M: not connected"); return; }
    KaalmRx& rx = *u.rx;
    const KaalmRxView v = rx.view();
    ImGui::BeginChild("##kmbody", ImVec2(0, std::max(300.f, ImGui::GetContentRegionAvail().y)), ImGuiChildFlags_None);
    ImDrawList* dl = ImGui::GetWindowDrawList();

    // lock row
    {
        const ImVec2 q = ImGui::GetCursorScreenPos();
        dl->AddCircleFilled(ImVec2(q.x + 8, q.y + ImGui::GetFrameHeight() * 0.5f), 6.f, v.locked ? kGreen() : kBlue());
        ImGui::Dummy(ImVec2(18, ImGui::GetFrameHeight()));
        ImGui::SameLine();
        ImGui::Text("%s", v.locked ? "Locked" : "Searching");
        ImGui::SameLine(0, 16); ImGui::TextDisabled("Profile"); ImGui::SameLine(); ImGui::Text("%s", v.profileText.c_str());
        ImGui::SameLine(0, 16); ImGui::TextDisabled("SNR"); ImGui::SameLine(); ImGui::Text("%.1f dB", (double)v.snrDb);
        ImGui::SameLine(0, 16); ImGui::TextDisabled("CPU"); ImGui::SameLine();
        ImGui::ProgressBar(std::min(1.f, v.cpu), ImVec2(70, ImGui::GetTextLineHeight()), "");
        ImGui::SameLine(); ImGui::Text("%.0f%%", (double)v.cpu * 100.0);
    }
    // profile (the receiver does not detect it by itself: pick the broadcast's)
    {
        using dect2::kaalm::ProfileId;
        static int cur = 0;
        const auto& all = dect2::kaalm::allProfiles();
        ImGui::SetNextItemWidth(190);
        if (ImGui::BeginCombo("Broadcast profile", dect2::kaalm::profileById(all[(size_t)cur]).name)) {
            for (size_t i = 0; i < all.size(); i++)
                if (ImGui::Selectable(dect2::kaalm::profileById(all[i]).name, (int)i == cur)) { cur = (int)i; rx.setProfile(all[i]); }
            ImGui::EndCombo();
        }
    }
    // audio quality: three layer bars
    {
        const int ok = v.audioLayersOk, tot = std::max(1, v.audioLayersTotal);
        ImGui::TextDisabled("Audio quality");
        ImGui::SameLine(0, 10);
        ImGui::TextUnformatted(v.quality.c_str());
        ImGui::SameLine(0, 20);
        indicator("Base", kGreen(), ok >= 1);
        ImGui::SameLine(0, 14); indicator("Stereo", kGreen(), ok >= 2);
        ImGui::SameLine(0, 14); indicator("Enhancement", kGreen(), ok >= tot && ok > 0);
    }
    ImGui::TextDisabled("Frames");
    ImGui::SameLine(); ImGui::Text("%llu received, %llu lost", (unsigned long long)v.superframes, (unsigned long long)v.lostSuperframes);
    ImGui::SameLine(0, 16); ImGui::TextDisabled("Concealed");
    ImGui::SameLine(); ImGui::Text("%llu", (unsigned long long)v.groupsConcealed);
    ImGui::SameLine(0, 16); ImGui::TextDisabled("Frame errors");
    ImGui::SameLine(); ImGui::Text("%llu", (unsigned long long)v.frameErrors);
    ImGui::Separator();

    // slots | station | picture
    if (ImGui::BeginTable("kmcols", 2, ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthStretch, 2.f);
        ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthFixed, 190.f);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        for (int i = 0; i < v.slots; i++) {
            const std::string nm = (v.slotInfo[(size_t)i].name.empty() ? std::string("...") : v.slotInfo[(size_t)i].name);
            char l[96];
            std::snprintf(l, sizeof l, "%c  %s", 'A' + i, nm.c_str());
            if (ImGui::RadioButton(l, v.selected == i)) { rx.setPlaySlot(i); }
            if (i + 1 < v.slots) ImGui::SameLine(0, 20);
        }
        const KaalmSlotView* si = v.selected >= 0 && v.selected < v.slots ? &v.slotInfo[(size_t)v.selected] : nullptr;
        field("Service", si ? si->name : std::string());
        field("Station", v.stationName);
        field("Callsign", v.callsign.empty() && si ? si->callsign : v.callsign);
        field("Now playing", v.nowPlaying);
        field("Region", v.country.empty() && v.language.empty() ? std::string() : v.country + " / " + v.language);
        ImGui::TextDisabled("About");
        ImGui::BeginChild("bio", ImVec2(0, 60), ImGuiChildFlags_Borders);
        ImGui::PushTextWrapPos(0);
        ImGui::TextUnformatted(v.bio.empty() ? "-" : v.bio.c_str());
        ImGui::PopTextWrapPos();
        ImGui::EndChild();
        ImGui::TableNextColumn();
        // the picture
        if (v.pictureSeq != u.picSeq) {
            u.picSeq = v.pictureSeq;
            u.picIndex = std::min(u.picIndex, std::max(0, (int)v.pictures.size() - 1));
            if (!v.pictures.empty()) uploadPicture(v.pictures[(size_t)u.picIndex]); else setPicture(nullptr, 0, 0);
        }
        const float side = 170.f;
        const ImVec2 p = ImGui::GetCursorScreenPos();
        if (u.pic) {
            const float s = std::min(side / (float)u.picW, side / (float)u.picH);
            ImGui::Image(u.pic->texture(), ImVec2((float)u.picW * s, (float)u.picH * s));
        } else {
            dl->AddRectFilled(p, ImVec2(p.x + side, p.y + side), ImGui::GetColorU32(ImGuiCol_ChildBg), 6.f);
            dl->AddRect(p, ImVec2(p.x + side, p.y + side), ImGui::GetColorU32(ImGuiCol_Border), 6.f);
            const char* t = "No picture";
            const ImVec2 ts = ImGui::CalcTextSize(t);
            dl->AddText(ImVec2(p.x + (side - ts.x) * 0.5f, p.y + (side - ts.y) * 0.5f), ImGui::GetColorU32(ImGuiCol_TextDisabled), t);
            ImGui::Dummy(ImVec2(side, side));
        }
        if (v.pictures.size() > 1) {
            if (ImGui::SmallButton("<") && u.picIndex > 0) { u.picIndex--; u.picSeq = ~0ull; }
            ImGui::SameLine(); ImGui::Text("%d / %d", u.picIndex + 1, (int)v.pictures.size());
            ImGui::SameLine(); if (ImGui::SmallButton(">") && u.picIndex + 1 < (int)v.pictures.size()) { u.picIndex++; u.picSeq = ~0ull; }
        } else if (!v.pictures.empty()) ImGui::TextDisabled("%s", v.pictures[0].title.c_str());
        ImGui::EndTable();
    }
    ImGui::Separator();

    // sound and recording
    ImGui::SetNextItemWidth(160);
    if (ImGui::SliderFloat("Volume", &u.volume, 0.f, 1.f, "%.2f")) rx.setVolume(u.volume);
    ImGui::SameLine();
    if (ImGui::Checkbox("Mute", &u.muted)) rx.setMuted(u.muted);
    ImGui::SameLine(0, 16);
    {
        bool rec = v.recording || u.recDirSet == "on";
        if (ImGui::Checkbox("Record to WAV", &rec)) {
            if (rec) {
                const std::string dir = configDir() + "/recordings";
                std::error_code ec;
                std::filesystem::create_directories(dir, ec);
                rx.setRecordDir(dir);
            }
            u.recDirSet = rec ? "on" : "";
            rx.setRecording(rec);
        }
        ImGui::SameLine(0, 10);
        if (v.recording) ImGui::TextDisabled("%s", v.recordPath.c_str());
    }
    ImGui::ProgressBar(std::min(1.f, v.level), ImVec2(120, ImGui::GetTextLineHeight()), "");
    ImGui::SameLine(); ImGui::TextDisabled("level");
    ImGui::EndChild();
    (void)a;
}

}  // namespace kaalapp
