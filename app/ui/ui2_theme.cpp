// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The look of the interface: palette_data.h applied to ImGui's style and the plots, and the Dark / Light / High contrast choice.
// The shared declarations are in ui2_internal.h.
#include "dect2/common/time_source.h"
#include "ui2_internal.h"
#include "palette_data.h"
#include "a11y_options.h"

using namespace ui2;

namespace ui2 {

UiTheme T;

void loadTheme() {
    const uipal::Palette& P = uipal::palette();
    auto v = [](const uipal::C& c) { return ImVec4(c.r, c.g, c.b, 1); };
    T.bg = v(P.bg); T.rail = v(P.rail); T.head = v(P.head); T.edge = v(P.edge); T.ctlEdge = v(P.ctlEdge); T.text = v(P.text); T.dim = v(P.dim); T.bright = v(P.bright);
    T.accent = v(P.accent); T.select = v(P.select); T.frame = v(P.frame); T.button = v(P.button); T.plotBg = v(P.plotBg);
    auto c8 = [](int r, int g, int b) { return ImVec4(r / 255.f, g / 255.f, b / 255.f, 1); };
    const ImVec4 s[8] = {T.accent, c8(210, 160, 70), c8(200, 90, 80), c8(150, 150, 150), c8(120, 170, 210), c8(180, 130, 190), c8(110, 180, 150), c8(230, 230, 230)};
    for (int k = 0; k < 8; k++) T.series[k] = s[k];
    const float part[5] = {0.85f, 0.30f, 0.50f, 0.75f, 1.f};   // the fills of older code (pal::remap), as shares of the accent
    for (int k = 0; k < 5; k++) pal::tones()[k] = IM_COL32((int)(T.accent.x * 255 * part[k]), (int)(T.accent.y * 255 * part[k]), (int)(T.accent.z * 255 * part[k]), 255);
    kit::syncTokens();
}

}  // namespace ui2

static void applyUiThemeBase(App& a);

namespace ui2 {


// Data folder (issue #383): where OnAir keeps maps, recordings and settings files. Chosen here, used from the next start; nothing is moved.
void dataFolderChoice() {
    static char buf[512];
    static bool init = false;
    if (!init) { init = true; snprintf(buf, sizeof buf, "%s", plat::dataDir().c_str()); }
    ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr("Data folder (applies after a restart; existing files are not moved)")); ImGui::PopTextWrapPos();   // wraps: it was cut in the value column
    ImGui::SetNextItemWidth(-1);
    ImGui::InputText("##datafolder", buf, sizeof buf);
    if (ImGui::SmallButton(tr("Browse..."))) { const std::string d = plat::openFolderDialog(); if (!d.empty()) snprintf(buf, sizeof buf, "%s", d.c_str()); }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Use this folder"))) plat::setDataDir(buf);
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Default"))) { plat::setDataDir(""); snprintf(buf, sizeof buf, "%s", plat::defaultDataDir().c_str()); }
}

// View > Time display: every time shown or exported (message lists, logs, status bars) in UTC or local time. Saved data stays UTC.
void timeDisplayChoice(bool menu) {
    const bool local = dect2::timefmt::zone() == dect2::timefmt::Zone::Local;
    ImGui::TextDisabled("%s", tr("Time display"));
    auto pick = [&](const char* name, bool isLocal) {
        const bool hit = menu ? ImGui::MenuItem(tr(name), nullptr, local == isLocal) : ImGui::RadioButton(tr(name), local == isLocal);
        if (hit && local != isLocal) {
            dect2::timefmt::setZone(isLocal ? dect2::timefmt::Zone::Local : dect2::timefmt::Zone::Utc);
            plat::prefs().setB("timeLocal", isLocal);
        }
    };
    pick(N_("UTC"), false);
    pick(N_("Local (this computer)"), true);
    bool lab = dect2::timefmt::label();
    const bool hit = menu ? ImGui::MenuItem(tr("Show (UTC) / (local) after times"), nullptr, lab) : ImGui::Checkbox(tr("Show (UTC) / (local) after times"), &lab);
    if (hit) { if (menu) lab = !lab; dect2::timefmt::setLabel(lab); plat::prefs().setB("timeLabel", lab); }
    // #218: one clock for every decoder's logs and exports. The computer clock is read when a result is decoded, so lost samples and
    // Stop / Start cannot shift it; signal time counts from the start of the stream (files and the time machine: the same on every run).
    ImGui::TextDisabled("%s", tr("Timestamps in logs and exports"));
    const bool sig = dect2::timesrc::source() == dect2::timesrc::Source::Signal;
    auto pickSrc = [&](const char* name, bool isSig) {
        const bool h = menu ? ImGui::MenuItem(tr(name), nullptr, sig == isSig) : ImGui::RadioButton(tr(name), sig == isSig);
        if (h && sig != isSig) {
            dect2::timesrc::setSource(isSig ? dect2::timesrc::Source::Signal : dect2::timesrc::Source::Computer);
            plat::prefs().setB("timeFromSignal", isSig);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(isSig ? "Times counted from the start of the signal: repeatable for recorded files, but they fall behind the clock when samples are lost." : "The computer's clock, read when each result is decoded. Best for a live radio."));
    };
    pickSrc(N_("From the computer clock"), false);
    pickSrc(N_("From the signal time"), true);
}

// Dark, Light (every colour's lightness turned over, main.cpp), High contrast (below)
void themeChoice(App& a, bool menu) {
    static const char* names[3] = {N_("Dark"), N_("Light (dark on white)"), N_("High contrast (black, white, yellow)")};
    const int cur = a.highContrast ? 2 : a.lightUi ? 1 : 0;
    for (int i = 0; i < 3; i++) {
        const bool hit = menu ? ImGui::MenuItem(tr(names[i]), nullptr, cur == i) : ImGui::RadioButton(tr(names[i]), cur == i);
        if (hit && i != cur) { a.lightUi = i == 1; a.highContrast = i == 2; savePrefs(a); }
    }
    if (a.highContrast) return;
    ImGui::TextDisabled("%s", tr("Background"));
    ImGui::SetNextItemWidth(160 * gUi);
    int t = a.uiBgTone;
    if (ImGui::SliderInt("##bgtone", &t, uipal::kToneMin, uipal::kToneMax, t == uipal::kGraphite ? tr("Graphite") : t <= 14 ? tr("Near black") : "%d")) a.uiBgTone = t;
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How light the grey of the windows and panels is. Text stays readable at every setting."));
    if (a.uiBgTone != uipal::kGraphite) { ImGui::SameLine(); if (ImGui::SmallButton(tr("Graphite"))) { a.uiBgTone = uipal::kGraphite; savePrefs(a); } }
}

}  // namespace ui2

// High contrast: black panes, white text and rules, yellow for what is selected or focused, 2 px outlines on everything, a 3 px tab
// overline. Dim text drawn from hard-coded greys is lifted to 7:1 on black when the frame is drawn (main.cpp, contrast.h).
static void applyHighContrast() {
    auto v4 = [](contrast::Rgb c) { return ImVec4(c.r, c.g, c.b, 1.f); };   // the colours are in ui/a11y_options.h, where the contrast test reads them
    const ImVec4 black = v4(a11y::kHcBlack), white = v4(a11y::kHcWhite), yellow = v4(a11y::kHcYellow), grey = v4(a11y::kHcGrey), hov = v4(a11y::kHcHover), act(0.05f, 0.05f, 0.55f, 1);
    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowBorderSize = s.FrameBorderSize = s.ChildBorderSize = s.PopupBorderSize = s.TabBarBorderSize = std::max(2.f, 2.f * gUi);
    s.TabBarOverlineSize = std::max(3.f, 3.f * gUi);
    ImVec4* c = s.Colors;
    c[ImGuiCol_WindowBg] = black; c[ImGuiCol_ChildBg] = ImVec4(0, 0, 0, 0); c[ImGuiCol_PopupBg] = black; c[ImGuiCol_MenuBarBg] = black;
    c[ImGuiCol_Border] = white; c[ImGuiCol_Separator] = white; c[ImGuiCol_SeparatorHovered] = yellow; c[ImGuiCol_SeparatorActive] = yellow;
    c[ImGuiCol_FrameBg] = grey; c[ImGuiCol_FrameBgHovered] = hov; c[ImGuiCol_FrameBgActive] = act;
    c[ImGuiCol_Button] = grey; c[ImGuiCol_ButtonHovered] = hov; c[ImGuiCol_ButtonActive] = act;
    c[ImGuiCol_Header] = ImVec4(0.14f, 0.14f, 0.14f, 1); c[ImGuiCol_HeaderHovered] = hov; c[ImGuiCol_HeaderActive] = act;
    c[ImGuiCol_Tab] = black; c[ImGuiCol_TabHovered] = hov; c[ImGuiCol_TabSelected] = ImVec4(0.16f, 0.16f, 0.16f, 1);
    c[ImGuiCol_TabDimmed] = black; c[ImGuiCol_TabDimmedSelected] = ImVec4(0.12f, 0.12f, 0.12f, 1); c[ImGuiCol_TabSelectedOverline] = yellow; c[ImGuiCol_TabDimmedSelectedOverline] = white;
    c[ImGuiCol_SliderGrab] = yellow; c[ImGuiCol_SliderGrabActive] = white; c[ImGuiCol_CheckMark] = yellow;
    c[ImGuiCol_ScrollbarBg] = black; c[ImGuiCol_ScrollbarGrab] = ImVec4(0.8f, 0.8f, 0.8f, 1); c[ImGuiCol_ScrollbarGrabHovered] = yellow; c[ImGuiCol_ScrollbarGrabActive] = white;
    c[ImGuiCol_ResizeGrip] = ImVec4(1.f, 0.90f, 0.f, 0.6f); c[ImGuiCol_ResizeGripHovered] = yellow; c[ImGuiCol_ResizeGripActive] = white;
    c[ImGuiCol_Text] = white; c[ImGuiCol_TextDisabled] = v4(a11y::kHcDimText); c[ImGuiCol_TextSelectedBg] = ImVec4(0.05f, 0.05f, 0.55f, 1);
    c[ImGuiCol_TableHeaderBg] = ImVec4(0.14f, 0.14f, 0.14f, 1); c[ImGuiCol_TableBorderStrong] = white; c[ImGuiCol_TableBorderLight] = ImVec4(0.6f, 0.6f, 0.6f, 1);
    c[ImGuiCol_TableRowBgAlt] = ImVec4(1, 1, 1, 0.08f);
    c[ImGuiCol_NavCursor] = yellow; c[ImGuiCol_NavWindowingHighlight] = yellow;
    pal::accentRef() = yellow;
    plt::Style& p = plt::GetStyle();
    const ImVec4 ser[8] = {yellow, ImVec4(0.f, 0.9f, 1.f, 1), ImVec4(1.f, 0.45f, 0.45f, 1), ImVec4(0.4f, 1.f, 0.4f, 1), ImVec4(1.f, 0.5f, 1.f, 1), white, ImVec4(1.f, 0.65f, 0.f, 1), ImVec4(0.6f, 0.75f, 1.f, 1)};
    for (int i = 0; i < 8; i++) p.AutoColors[i] = ser[i];
    p.PlotBg = black; p.Border = white; p.Grid = ImVec4(0.8f, 0.8f, 0.8f, 0.40f); p.Text = white;
}

void applyUiTheme(App& a) {
    applyUiThemeBase(a);
    if (a.highContrast) applyHighContrast();
    touch::applyMetrics(ImGui::GetStyle());   // last, and only ever raises sizes, so it is safe to repeat every frame
}

static void applyUiThemeBase(App& a) {
    static ImGuiStyle base;
    static plt::Style basePlot;
    static bool have = false;
    static int key = -1;
    static float scale = 0;
    static int epoch = -1;
    if (!have) { base = ImGui::GetStyle(); basePlot = plt::GetStyle(); have = true; scale = gUi; }
    // the window went to a monitor with another display scale: main.cpp has just reset the style at that scale, and the look is applied
    // again with its sizes at the new one
    if (gUi != scale || epoch != gStyleEpoch) { base = ImGui::GetStyle(); basePlot.Scale = gUi; scale = gUi; epoch = gStyleEpoch; key = -1; }
    const int want = (a.highContrast ? 1 : 0) + 2 * a.uiBgTone;   // High contrast draws over this: leaving it puts the colours back
    if (want != key) uipal::setTone(a.uiBgTone);
    if (want == key) return;
    key = want;
    ImGui::GetStyle() = base;
    plt::GetStyle() = basePlot;
    loadTheme();
    pal::accentRef() = T.accent;
    if (a.wf.map == -1) a.wf.map = Waterfall::NavyHeat;
    a.wf.palette();
    // the colour map needs a tighter range than the engine's default to show the noise floor as dark
    if (a.wf.minDb == -100 && a.wf.maxDb == -32) { a.wf.minDb = -88; a.wf.maxDb = -36; }

    // square corners, flat fills, tight rows; blue marks the selection only. 5.5 "style C": no outlines on frames, buttons, panels, pop-ups
    // or tab strips; what is a control, a panel or a pop-up shows by its fill (palette_data.h keeps those fills apart in every brightness).
    // High contrast draws its 2 px outlines over this (applyHighContrast).
    auto fade = [](const ImVec4& v, float al) { return ImVec4(v.x, v.y, v.z, al); };
    auto mixc = [](const ImVec4& a, const ImVec4& b, float t) { return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, 1); };
    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowRounding = s.FrameRounding = s.ChildRounding = s.PopupRounding = s.TabRounding = s.GrabRounding = s.ScrollbarRounding = 0;
    s.FramePadding = ImVec2(6 * gUi, 2 * gUi); s.ItemSpacing = ImVec2(6 * gUi, 3 * gUi); s.CellPadding = ImVec2(4 * gUi, 1 * gUi);
    s.FrameBorderSize = 0; s.ChildBorderSize = 0; s.PopupBorderSize = 0; s.WindowBorderSize = 0; s.TabBarBorderSize = 0; s.TabBarOverlineSize = 2 * gUi;
    s.ScrollbarSize = 11 * gUi; s.GrabMinSize = 3 * gUi;
    const ImVec4 hov = mixc(T.button, T.bright, 0.10f);
    ImVec4* c = s.Colors;
    c[ImGuiCol_WindowBg] = T.bg; c[ImGuiCol_ChildBg] = ImVec4(0, 0, 0, 0); c[ImGuiCol_PopupBg] = T.head; c[ImGuiCol_MenuBarBg] = T.rail;   // a pop-up: lighter than what it opens over
    c[ImGuiCol_TitleBg] = T.head; c[ImGuiCol_TitleBgActive] = T.head; c[ImGuiCol_TitleBgCollapsed] = T.head;
    c[ImGuiCol_Border] = T.ctlEdge; c[ImGuiCol_Separator] = T.edge; c[ImGuiCol_SeparatorHovered] = T.accent; c[ImGuiCol_SeparatorActive] = T.accent;
    c[ImGuiCol_Text] = T.text; c[ImGuiCol_TextDisabled] = T.dim; c[ImGuiCol_TextSelectedBg] = fade(T.accent, 0.35f);
    c[ImGuiCol_FrameBg] = T.frame; c[ImGuiCol_FrameBgHovered] = mixc(T.frame, T.bright, 0.08f); c[ImGuiCol_FrameBgActive] = mixc(T.frame, T.accent, 0.25f);
    c[ImGuiCol_Button] = T.button; c[ImGuiCol_ButtonHovered] = hov; c[ImGuiCol_ButtonActive] = T.select;
    c[ImGuiCol_Header] = T.select; c[ImGuiCol_HeaderHovered] = fade(T.bright, 0.08f); c[ImGuiCol_HeaderActive] = T.select;
    c[ImGuiCol_Tab] = fade(T.bright, 0.f); c[ImGuiCol_TabHovered] = fade(T.bright, 0.07f); c[ImGuiCol_TabSelected] = fade(T.bright, 0.f); c[ImGuiCol_TabSelectedOverline] = T.accent;   // the selected tab: its name bright, a blue line under it
    c[ImGuiCol_TabDimmed] = fade(T.bright, 0.f); c[ImGuiCol_TabDimmedSelected] = fade(T.bright, 0.f); c[ImGuiCol_TabDimmedSelectedOverline] = T.accent;
    c[ImGuiCol_SliderGrab] = mixc(T.frame, T.dim, 0.7f);   // darker than the value text drawn over it ("0.00 kHz" read as "0.00|kHz" with a bright one)
    c[ImGuiCol_SliderGrabActive] = T.accent; c[ImGuiCol_CheckMark] = T.accent;
    c[ImGuiCol_NavCursor] = T.accent;   // the keyboard focus ring
    c[ImGuiCol_ScrollbarBg] = T.bg; c[ImGuiCol_ScrollbarGrab] = ImVec4(T.dim.x, T.dim.y, T.dim.z, 0.55f);   // visible on the panels (the button colour was not: cut rows looked like the end)
    c[ImGuiCol_ScrollbarGrabHovered] = hov; c[ImGuiCol_ScrollbarGrabActive] = T.accent;
    c[ImGuiCol_TableRowBgAlt] = ImVec4(0, 0, 0, 0); c[ImGuiCol_TableHeaderBg] = T.head; c[ImGuiCol_TableBorderLight] = fade(T.edge, 0.6f); c[ImGuiCol_TableBorderStrong] = T.edge;   // table headings and section bars (typo::collapsingHeader): set apart by their fill
    plt::Style& p = plt::GetStyle();
    for (int i = 0; i < 8; i++) p.AutoColors[i] = T.series[i];
    p.PlotBg = T.plotBg; p.Border = T.edge; p.Grid = ImVec4(0.72f, 0.72f, 0.72f, 0.10f); p.Text = T.dim;
}
