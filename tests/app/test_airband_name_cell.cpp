// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #844: the airband channel table's Name cell. A click (button held for a few frames, in a movable window) opens the field with the keyboard
// in it, typing and Enter rename, right-click removes; also for a channel with no name, clicked well to the right of its "-".
#include "../../app/airband/name_cell.h"
#include <cstdio>

static int fails = 0;
static void check(bool ok, const char* what) { if (!ok) { printf("FAIL: %s\n", what); fails++; } }

static std::string label;
static int editing = -1, removes = 0, renames = 0;
static bool editFocus = false;
static char buf[64];
static ImVec2 cell;

static void frame() {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(800, 600);
    io.DeltaTime = 1.f / 60.f;
    ImGui::NewFrame();
    ImGui::SetNextWindowPos(ImVec2(100, 100), ImGuiCond_Once);
    ImGui::SetNextWindowSize(ImVec2(300, 200));
    ImGui::Begin("##channels", nullptr, ImGuiWindowFlags_NoSavedSettings);
    cell = ImGui::GetCursorScreenPos();
    const airui::NameAct act = airui::nameCell(label, 0, editing, editFocus, buf, sizeof buf, 110);
    if (act == airui::NameAct::Remove) removes++;
    if (act == airui::NameAct::Renamed) renames++;
    ImGui::End();
    ImGui::Render();
}
static void frames(int n) { for (int i = 0; i < n; i++) frame(); }
static void click(int button) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(cell.x + 60, cell.y + 6);
    frames(2);
    io.AddMouseButtonEvent(button, true);
    frames(4);
    io.AddMouseButtonEvent(button, false);
    frames(30);   // long enough that the next click is not a double click
}
static void rename(const char* text) {
    ImGuiIO& io = ImGui::GetIO();
    click(0);
    check(editing == 0, "click opens the field");
    io.AddInputCharactersUTF8(text);
    frames(2);
    io.AddKeyEvent(ImGuiKey_Enter, true);
    frames(2);
    io.AddKeyEvent(ImGuiKey_Enter, false);
    frames(2);
}

int main() {
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    unsigned char* px; int w, h;
    io.Fonts->GetTexDataAsRGBA32(&px, &w, &h);
    frames(3);

    rename("Tower");
    check(label == "Tower" && renames == 1 && editing == -1, "an unnamed channel gets the typed name");
    rename("Ground");   // the old name is selected when the field opens, so typing replaces it
    check(label == "Ground" && renames == 2, "a named channel is renamed");
    click(1);
    check(removes == 1, "right-click removes a named channel");
    label.clear();
    frames(2);
    click(1);
    check(removes == 2, "right-click removes an unnamed channel");

    ImGui::DestroyContext();
    if (!fails) printf("airband_name_cell: all passed\n");
    return fails ? 1 : 0;
}
