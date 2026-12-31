// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #1119: a message under the ADC meter came and went, and the controls below it moved away from the pointer. Its place keeps one height
// (app/ui/steady_text.h), a long message scrolls inside it, and the meter strip of the side panel uses it.
#include "../../app/ui/steady_text.h"
#include "imgui_internal.h"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

static int fails = 0;
static void check(bool ok, const char* what) { if (!ok) { printf("FAIL: %s\n", what); fails++; } }

struct Seen { float below = 0, scroll = 0; };
static Seen frame(float width, const char* text) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(1000, 600);
    io.DeltaTime = 1.f / 60.f;
    Seen r;
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(width, 500));
    ImGui::Begin("##panel", nullptr, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDecoration);
    ImGui::TextUnformatted("ADC");
    steadyText("##note", 2, ImVec4(1, 1, 1, 1), text);
    ImGui::Button("Below");
    r.below = ImGui::GetItemRectMin().y;
    ImGui::End();
    ImGui::Render();
    for (ImGuiWindow* w : ImGui::GetCurrentContext()->Windows) if (std::string(w->Name).find("##note") != std::string::npos) r.scroll = w->ScrollMax.y;   // how far the text can scroll
    return r;
}

// the same with the show / hide control, in one font size; the mouse is at (mx, my)
struct Folded { float textTop = 0, below = 0; bool tip = false, mark = false, hovered = false; };
static Folded foldFrame(float width, float font, SteadyFold& fold, const char* text, float mx = -1000, float my = -1000, bool down = false) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(1000, 600);
    io.DeltaTime = 1.f / 60.f;
    io.AddMousePosEvent(mx, my);
    io.AddMouseButtonEvent(0, down);
    Folded r;
    ImGui::NewFrame();
    ImGui::PushFont(nullptr, font);
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(width, 500));
    ImGui::Begin("##fold", nullptr, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDecoration);
    ImGui::TextUnformatted("ADC");
    r.textTop = ImGui::GetCursorScreenPos().y;
    r.hovered = steadyText("##place", 2, ImVec4(1, 1, 1, 1), text, &fold);
    r.mark = ImGui::GetItemRectSize().x > ImGui::CalcTextSize("(!)").x - 1 && ImGui::GetItemRectMin().x > ImGui::GetWindowPos().x + ImGui::GetStyle().WindowPadding.x + 1;
    ImGui::Button("Below");
    r.below = ImGui::GetItemRectMin().y;
    for (ImGuiWindow* w : ImGui::GetCurrentContext()->Windows) if ((w->Flags & ImGuiWindowFlags_Tooltip) && w->Active) r.tip = true;
    ImGui::End();
    ImGui::PopFont();
    ImGui::Render();
    return r;
}

static int saved = -1;
static void foldTests(const std::string& longText) {
    const std::string veryLong = longText + "; " + longText + "; " + longText + "; " + longText;
    for (float font : {13.f, 17.5f, 26.f}) for (float width : {180.f, 340.f}) {
        float height[2] = {0, 0};
        for (int open = 0; open < 2; open++) {
            SteadyFold f;
            f.open = open != 0;
            float below = -1;
            for (const std::string& t : {std::string(), std::string("(!) Weak signal"), longText, veryLong, std::string()})
                for (int i = 0; i < 3; i++) {
                    const Folded s = foldFrame(width, font, f, t.c_str());
                    if (below < 0) below = s.below;
                    check(s.below == below, "with a fold: the control below the message moved");
                    height[open] = s.below - s.textTop;
                    if (!open) check(s.mark == !t.empty(), "folded: \"(!)\" does not follow the message");
                }
        }
        const float line = std::ceil(font), gap = ImGui::GetStyle().ItemSpacing.y;
        check(std::fabs(height[0] - line - gap) <= 1, "folded: the place is not one line");
        check(std::fabs(height[1] - std::ceil(2 * font) - gap) <= 1, "open: the place is not two lines");
    }
    // a click on the control folds, a second one unfolds, both are saved; the pointer on the text or on "(!)" gives a tooltip
    SteadyFold f;
    f.save = [](bool open) { saved = open; };
    const Folded at = foldFrame(300, 13, f, longText.c_str());
    const float x = ImGui::GetStyle().WindowPadding.x + 6, y = at.textTop + 6;
    auto click = [&] { for (int i = 0; i < 6; i++) foldFrame(300, 13, f, longText.c_str(), x, y, i == 2 || i == 3); };
    auto hover = [&] { Folded r; for (int i = 0; i < 4; i++) r = foldFrame(300, 13, f, longText.c_str(), x + 24, y); return r; };
    check(!at.hovered && !at.tip, "a tooltip without the pointer on the text");
    Folded h = hover();
    check(h.hovered && h.tip, "open: no tooltip over the text");
    click();
    check(!f.open && saved == 0, "the control does not fold the place, or its state is not saved");
    h = hover();
    check(h.hovered && h.tip, "folded: no tooltip over \"(!)\"");
    click();
    check(f.open && saved == 1, "the control does not unfold the place, or its state is not saved");
}

static std::string slurp(const std::string& path) {
    std::ifstream f(DECT2_SOURCE_DIR "/" + path);
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
}

int main() {
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    unsigned char* px; int w, h;
    ImGui::GetIO().Fonts->GetTexDataAsRGBA32(&px, &w, &h);
    const std::string longText = "(!) Weak signal: " + std::string("more gain does not help here, a better antenna or a preamplifier at the antenna does; ") + "the noise of the radio itself is far below the noise of the band";
    for (float width : {160.f, 260.f, 420.f, 900.f}) {
        Seen none, brief, full;
        for (int i = 0; i < 4; i++) none = frame(width, "");
        for (int i = 0; i < 4; i++) brief = frame(width, "(!) Weak signal");
        for (int i = 0; i < 4; i++) full = frame(width, longText.c_str());
        check(none.below == brief.below && none.below == full.below, "the control below the message moved");
        check(brief.scroll == 0, "a short message scrolls");
        if (width < 300) check(full.scroll > 0, "a long message in a narrow panel cannot be read to its end");
    }
    foldTests(longText);
    ImGui::DestroyContext();
    // the panels with a level meter draw its message through the one helper, and its state is kept with the settings and in a backup
    for (const char* m : {"fm", "isdbt", "atsc3", "cmmb", "dab", "dtmb"}) {
        const std::string t = slurp(std::string("app/") + m + "/" + m + "_ui.cpp");
        check(t.find("adcNote(a, adc, ") != std::string::npos && t.find("tr(\"ADC level low") == std::string::npos, m);
    }
    check(slurp("app/ui/statusbar.cpp").find("steadyText(\"##adcnote\"") != std::string::npos, "the TV status lines do not keep the place of the message");
    check(slurp("app/ui/widgets.cpp").find("setB(\"msgAreaOpen\"") != std::string::npos, "the show / hide state is not saved");
    check(slurp("core/src/backup/backup.cpp").find("\"msgAreaOpen\"") != std::string::npos, "the show / hide state is not in the backup list");

    std::ifstream f(DECT2_SOURCE_DIR "/app/panels/autogain_ui.cpp");
    std::stringstream s;
    s << f.rdbuf();
    check(s.str().find("steadyText(\"##agadvice\"") != std::string::npos, "the ADC meter strip of the side panel does not keep the place of its message");
    printf(fails ? "steady text: %d failed\n" : "steady text: all passed\n", fails);
    return fails != 0;
}
