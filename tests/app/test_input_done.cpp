// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A limit that deletes (keep at most N clips) must not act on a number half typed: a user with 50 clips typed 25 and was left with 2, the
// field applied the "2" at once. kit::inputIntDone applies the typed number when the typing is done (Enter, a click elsewhere), never in
// between; Escape keeps the old value; the + button applies at once.
#include "../../app/ui/kit/input_done.h"
#include <cstdio>
#include <vector>

static int fails = 0;
static void check(bool ok, const char* what) { if (!ok) { printf("FAIL: %s\n", what); fails++; } }

static int gValue = 50;
static std::vector<int> gApplied;     // every value the field applied, in order
static ImVec2 gField, gPlus, gAway;   // where to click: the text, the + button, an empty spot of the window

static void frame() {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(800, 600);
    io.DeltaTime = 1.f / 60.f;
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(500, 300));
    ImGui::Begin("w", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    ImGui::SetNextItemWidth(200);
    if (kit::inputIntDone("Keep at most (clips)", &gValue, 0, 100000)) gApplied.push_back(gValue);
    const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    gField = ImVec2(a.x + 12, (a.y + b.y) / 2);
    gPlus = ImVec2(a.x + 200 - ImGui::GetFrameHeight() / 2, (a.y + b.y) / 2);   // the - and + buttons sit at the right end of the 200 px
    gAway = ImVec2(a.x + 20, b.y + 120);
    ImGui::End();
    ImGui::Render();
}
// a number with decimals (a frequency typed in MHz): the same rule
static double gMhz = 100.0;
static int gMhzApplied = 0;
static ImVec2 gMhzField;
static void frameD() {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(800, 600);
    io.DeltaTime = 1.f / 60.f;
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(500, 300));
    ImGui::Begin("d", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    ImGui::SetNextItemWidth(200);
    if (kit::inputDoubleDone("##mhz", &gMhz, "%.4f")) gMhzApplied++;
    const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    gMhzField = ImVec2(a.x + 190, (a.y + b.y) / 2);   // right of the text: the cursor lands at its end
    gAway = ImVec2(a.x + 20, b.y + 120);
    ImGui::End();
    ImGui::Render();
}
static void (*gFrame)() = nullptr;

static void frames(int n = 2) { for (int i = 0; i < n; i++) gFrame ? gFrame() : frame(); }
static void click(ImVec2 p) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(p.x, p.y); frames();
    io.AddMouseButtonEvent(0, true); frames();
    io.AddMouseButtonEvent(0, false); frames();
}
static void type(char c) { ImGui::GetIO().AddInputCharacter((unsigned)c); frames(); }
static void key(ImGuiKey k) { ImGuiIO& io = ImGui::GetIO(); io.AddKeyEvent(k, true); frames(); io.AddKeyEvent(k, false); frames(); }

int main() {
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    unsigned char* px; int tw, th;
    io.Fonts->GetTexDataAsRGBA32(&px, &tw, &th);
    frames(3);

    // 1. 50 -> type 2, 5: nothing applied while typing; Enter applies 25, and only 25
    click(gField);
    type('2');
    check(gValue == 50 && gApplied.empty(), "after typing 2 the limit is still 50 (the 2 was not applied)");
    type('5');
    check(gValue == 50 && gApplied.empty(), "after typing 25 the limit is still 50 until the typing is done");
    key(ImGuiKey_Enter);
    check(gValue == 25, "Enter applies 25");
    check(gApplied.size() == 1 && gApplied[0] == 25, "25 is the only value applied (never 2)");
    printf("typed 25 and Enter: value %d, applied %zu time(s)\n", gValue, gApplied.size());

    // 2. type 7, then click elsewhere: applied on leaving the field
    gApplied.clear();
    click(gField);
    type('7');
    check(gValue == 25 && gApplied.empty(), "typing 7 is not applied yet");
    click(gAway);
    check(gValue == 7 && gApplied.size() == 1, "a click elsewhere applies 7");

    // 3. Escape keeps the old value
    gApplied.clear();
    click(gField);
    type('3');
    key(ImGuiKey_Escape);
    frames(3);
    check(gValue == 7 && gApplied.empty(), "Escape keeps 7");

    // 4. the + button applies at once
    gApplied.clear();
    click(gPlus);
    check(gValue == 8 && gApplied.size() == 1, "the + button applies at once (7 -> 8)");
    printf("after Escape and +: value %d\n", gValue);

    gFrame = frameD;
    frames(3);
    click(gMhzField);
    for (int i = 0; i < 12; i++) key(ImGuiKey_Backspace);
    for (const char* c = "1090.1234"; *c; c++) type(*c);
    check(gMhz == 100.0 && gMhzApplied == 0, "a frequency is not applied while it is typed");
    click(gAway);
    check(gMhz == 1090.1234 && gMhzApplied == 1, "a click elsewhere applies the typed frequency exactly");

    ImGui::DestroyContext();
    printf(fails ? "input_done: %d FAILED\n" : "input_done: all passed\n", fails);
    return fails ? 1 : 0;
}
