// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "picture_ui.h"
#include "file_dialog_images.h"
#include "../gfx/gfx.h"
#include "imgui.h"
#include <cstdio>
#include <map>
#include <memory>
#include <string>

namespace kaalapp {
namespace {

struct Thumb { std::unique_ptr<gfx::Image> img; const void* data = nullptr; };

// Preview textures by picture id; rebuilt when a picture is re-encoded (its preview data moved).
std::map<int, Thumb>& thumbs() { static std::map<int, Thumb> m; return m; }

ImTextureID thumbFor(gfx::Backend* b, const PreparedPicture& p) {
    if (!b || p.preview.empty()) return ImTextureID(0);
    Thumb& t = thumbs()[p.id];
    if (!t.img || t.data != p.preview.px.data()) {
        t.img.reset(b->createImage(p.preview.w, p.preview.h, 0xFF000000u));
        if (t.img) t.img->update(0, 0, p.preview.w, p.preview.h, reinterpret_cast<const uint32_t*>(p.preview.px.data()));
        t.data = p.preview.px.data();
    }
    return t.img ? t.img->texture() : ImTextureID(0);
}

std::string basename(const std::string& p) {
    size_t i = p.find_last_of("/\\");
    return i == std::string::npos ? p : p.substr(i + 1);
}

}  // namespace

bool drawPictureEditor(PictureSet& set, gfx::Backend* backend, double bitsPerSec) {
    static std::string msg;
    bool changed = false;
    ImGui::PushID("kaal_pictures");

    ImGui::BeginDisabled(set.items.size() >= size_t(kPicMaxItems));
    if (ImGui::Button("Add picture...")) {
        std::string path = pickImageFile();
        if (!path.empty()) {
            std::string err;
            if (set.add(path, err)) { msg.clear(); changed = true; } else msg = err;
        }
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::TextDisabled("%d of %d pictures", int(set.items.size()), kPicMaxItems);
    if (!msg.empty()) ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "%s", msg.c_str());

    float kb = set.targetBytes / 1000.f;
    ImGui::SetNextItemWidth(220);
    if (ImGui::SliderFloat("Target size (kB)", &kb, kPicMinTarget / 1000.f, kPicMaxTarget / 1000.f, "%.0f kB")) {
        set.targetBytes = int(kb * 1000.f + 0.5f);
        changed = true;   // re-encoded when the slider is released, see below
    }
    bool released = ImGui::IsItemDeactivatedAfterEdit();
    int fit = set.fit == FitMode::Letterbox ? 1 : 0;
    ImGui::TextUnformatted("Fit:"); ImGui::SameLine();
    bool fitChanged = ImGui::RadioButton("Crop to fill", &fit, 0);
    ImGui::SameLine();
    fitChanged |= ImGui::RadioButton("Whole picture (bars)", &fit, 1);
    if (fitChanged) { set.fit = fit ? FitMode::Letterbox : FitMode::Crop; changed = true; }
    if (released || fitChanged) set.reprepare();

    int del = -1, up = -1, down = -1, logo = -2;
    for (int i = 0; i < int(set.items.size()); i++) {
        const PreparedPicture& p = set.items[i];
        ImGui::PushID(p.id);
        ImGui::Separator();
        ImTextureID tex = thumbFor(backend, p);
        if (tex) ImGui::Image(tex, ImVec2(80, 60)); else ImGui::Dummy(ImVec2(80, 60));
        ImGui::SameLine();
        ImGui::BeginGroup();
        ImGui::Text("%s%s", basename(p.source).c_str(), i == set.logoIndex ? "  (logo)" : "");
        ImGui::TextDisabled("%.1f kB, quality %d, %.0f s on air", p.jpeg.size() / 1000.0, p.quality, p.seconds(bitsPerSec));
        if (p.overTarget) ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "Larger than the target even at the lowest quality.");
        bool isLogo = i == set.logoIndex;
        if (ImGui::Checkbox("Logo", &isLogo)) logo = isLogo ? i : -1;
        ImGui::SameLine(); if (ImGui::SmallButton("Up") && i > 0) up = i;
        ImGui::SameLine(); if (ImGui::SmallButton("Down") && i + 1 < int(set.items.size())) down = i;
        ImGui::SameLine(); if (ImGui::SmallButton("Remove")) del = i;
        ImGui::EndGroup();
        ImGui::PopID();
    }
    if (logo != -2) { set.setLogo(logo); changed = true; }
    if (up >= 0) { set.move(up, -1); changed = true; }
    if (down >= 0) { set.move(down, 1); changed = true; }
    if (del >= 0) { thumbs().erase(set.items[del].id); set.remove(del); changed = true; }

    ImGui::Separator();
    if (set.items.empty()) ImGui::TextDisabled("No pictures yet.");
    else ImGui::Text("One carousel turn: %.1f kB, %.0f s at %.1f kbit/s", set.totalBytes() / 1000.0, set.totalSeconds(bitsPerSec), bitsPerSec / 1000.0);
    ImGui::PopID();
    return changed;
}

}  // namespace kaalapp
