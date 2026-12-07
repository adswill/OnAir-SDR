// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #590 / #829: an open modal drawn at 14x26 px blocks clicks on the windows behind it (the setup wizard "reacts to hover, ignores clicks").
// closeStrayModals() must close it, leave a normal modal alone, and let a button behind it be clicked afterwards.
#include "../../app/ui/input_guard.h"
#include <cstdio>

static int fails = 0, clicks = 0;
static void check(bool ok, const char* what) { if (!ok) { printf("FAIL: %s\n", what); fails++; } }

static ImVec2 gBtn;
static void frame(bool guard, bool tiny, bool modal) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(800, 600);
    io.DeltaTime = 1.f / 60.f;
    ImGui::NewFrame();
    if (guard) ui::closeStrayModals();
    ImGui::SetNextWindowPos(ImVec2(100, 100));
    ImGui::SetNextWindowSize(ImVec2(300, 200));
    ImGui::Begin("##wizard", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    if (ImGui::Button("Next", ImVec2(80, 30))) clicks++;
    gBtn = ImVec2(ImGui::GetItemRectMin().x + 10, ImGui::GetItemRectMin().y + 10);
    ImGui::End();
    if (modal) {
        ImGui::SetNextWindowSize(tiny ? ImVec2(14, 26) : ImVec2(300, 120));
        ImGui::SetNextWindowPos(ImVec2(400, 300), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
        if (ImGui::BeginPopupModal("##stray", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings)) {
            ImGui::TextUnformatted("note");
            ImGui::EndPopup();
        }
    }
    ImGui::Render();
}

// frames with the modal opened on the first one
static void run(int n, bool guard, bool tiny) {
    for (int i = 0; i < n; i++) {
        frame(guard, tiny, true);
    }
}

static void click(bool guard) {
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(gBtn.x, gBtn.y);
    frame(guard, true, true);
    frame(guard, true, true);
    io.AddMouseButtonEvent(0, true);
    for (int i = 0; i < 3; i++) frame(guard, true, true);
    io.AddMouseButtonEvent(0, false);
    for (int i = 0; i < 3; i++) frame(guard, true, true);
}

static void openStray(bool tiny) {
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(800, 600);
    io.DeltaTime = 1.f / 60.f;
    ImGui::NewFrame();
    ImGui::OpenPopup("##stray");
    ImGui::Render();
    (void)tiny;
}

int main() {
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    unsigned char* px; int tw, th;
    io.Fonts->GetTexDataAsRGBA32(&px, &tw, &th);

    frame(false, false, false);   // the wizard's button position
    frame(false, false, false);

    // 1. a tiny modal, no guard: it is open and the click behind it is lost (the test really reproduces the bug)
    openStray(true);
    run(6, false, true);
    check(ImGui::IsPopupOpen("##stray"), "the tiny modal is open");
    clicks = 0; click(false);
    check(clicks == 0, "without the guard the tiny modal swallows the click");

    // 2. with the guard it is closed and the click lands
    run(6, true, true);
    check(!ImGui::IsPopupOpen("##stray"), "the guard closes the tiny modal");
    clicks = 0; click(true);
    check(clicks == 1, "after the guard the click reaches the wizard button");

    // 3. a normal modal stays
    openStray(false);
    run(8, true, false);
    check(ImGui::IsPopupOpen("##stray"), "the guard leaves a normal modal open");

    ImGui::DestroyContext();
    if (fails) { printf("%d failures\n", fails); return 1; }
    printf("OK\n");
    return 0;
}
