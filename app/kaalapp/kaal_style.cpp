// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "kaal_style.h"
#include "dect2/common/inflate.h"
#include "ui/typo_fonts.inc"
#include <vector>

namespace kaalapp {

namespace {
ImFont* gBig = nullptr;

ImFont* add(ImGuiIO& io, std::vector<uint8_t>& raw, const unsigned char* z, size_t zn, float size) {
    if (!dect2::inflateRaw(z, zn, raw) || raw.empty()) return nullptr;
    ImFontConfig c;
    c.FontDataOwnedByAtlas = false;   // raw keeps the bytes
    c.OversampleH = 2; c.OversampleV = 2;
    return io.Fonts->AddFontFromMemoryTTF(raw.data(), (int)raw.size(), size, &c);
}
}  // namespace

ImFont* bigFont() { return gBig; }

void setupStyle(ImGuiIO& io) {
    static std::vector<uint8_t> inter, mono;
    ImFont* text = add(io, inter, kFont_Inter_Regular, sizeof kFont_Inter_Regular, 16.f);
    gBig = add(io, mono, kFont_JetBrainsMono_Regular, sizeof kFont_JetBrainsMono_Regular, 34.f);
    if (text) io.FontDefault = text;
    ImGuiStyle& st = ImGui::GetStyle();
    ImGui::StyleColorsDark(&st);
    st.WindowPadding = ImVec2(12, 10); st.FramePadding = ImVec2(8, 5); st.ItemSpacing = ImVec2(9, 7); st.ItemInnerSpacing = ImVec2(6, 4);
    st.CellPadding = ImVec2(6, 4); st.ScrollbarSize = 11; st.GrabMinSize = 10;
    st.FrameRounding = 5; st.TabRounding = 5; st.ChildRounding = 6; st.PopupRounding = 6; st.GrabRounding = 4; st.ScrollbarRounding = 6;
    st.FrameBorderSize = 0; st.WindowBorderSize = 0; st.SeparatorTextBorderSize = 1;
    ImVec4* c = st.Colors;
    c[ImGuiCol_WindowBg] = ImVec4(0.075f, 0.080f, 0.092f, 1);
    c[ImGuiCol_ChildBg] = ImVec4(0.095f, 0.102f, 0.118f, 1);
    c[ImGuiCol_FrameBg] = ImVec4(0.130f, 0.140f, 0.160f, 1);
    c[ImGuiCol_FrameBgHovered] = ImVec4(0.170f, 0.185f, 0.210f, 1);
    c[ImGuiCol_Text] = ImVec4(0.90f, 0.91f, 0.92f, 1);
    c[ImGuiCol_TextDisabled] = ImVec4(0.56f, 0.59f, 0.62f, 1);
    c[ImGuiCol_Button] = ImVec4(0.17f, 0.30f, 0.50f, 1);
    c[ImGuiCol_ButtonHovered] = ImVec4(0.22f, 0.38f, 0.62f, 1);
    c[ImGuiCol_ButtonActive] = ImVec4(0.14f, 0.26f, 0.44f, 1);
    c[ImGuiCol_Tab] = ImVec4(0.12f, 0.13f, 0.15f, 1);
    c[ImGuiCol_TabHovered] = ImVec4(0.22f, 0.38f, 0.62f, 1);
    c[ImGuiCol_TabSelected] = ImVec4(0.17f, 0.30f, 0.50f, 1);
    c[ImGuiCol_Header] = ImVec4(0.17f, 0.30f, 0.50f, 0.6f);
    c[ImGuiCol_SliderGrab] = ImVec4(0.35f, 0.58f, 0.92f, 1);
    c[ImGuiCol_CheckMark] = ImVec4(0.35f, 0.58f, 0.92f, 1);
}

}  // namespace kaalapp
