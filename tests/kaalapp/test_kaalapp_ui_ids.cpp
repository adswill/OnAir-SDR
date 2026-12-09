// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: draws every tab headless for a few frames (every collapsed section open) and fails on any Dear ImGui ID conflict or error.
// This file is built with its own ImGui copy compiled with IMGUI_DEBUG_HIGHLIGHT_ALL_ID_CONFLICTS, which records every ID used twice in a frame
// (the popup the user sees: "Programmer error: N visible items with conflicting ID").
#include "ui.h"
#include "imgui.h"
#include "imgui_internal.h"
#include <cstdio>
#include <cstdlib>
#include <string>
#include <unistd.h>
#include "../common/test_util.h"

static int errorCount = 0;
static void onError(ImGuiContext*, void*, const char* msg) { printf("imgui error: %s\n", msg); errorCount++; }

int main() {
    char dir[] = "/tmp/kaalapp_ids_XXXXXX";
    if (!mkdtemp(dir)) return 2;
    setenv("ONAIR_KAAL_CONFIG_DIR", dir, 1);
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(1100, 700);
    io.ConfigDebugHighlightIdConflicts = true;
    io.ConfigErrorRecoveryEnableAssert = false;
    ImGui::GetCurrentContext()->ErrorCallback = onError;
    io.Fonts->AddFontDefault();
    io.Fonts->Build();

    kaalapp::AppState app;
    app.mute = true;
    app.expandAll = true;
    kaalapp::loadSettings(app);
    int conflicts = 0, frames = 0;
    for (int tab = 0; tab < 4; tab++) {
        for (int f = 0; f < 4; f++) {
            if (f == 0) app.startTab = tab;
            io.DeltaTime = 1.f / 60.f;
            ImGui::NewFrame();
            kaalapp::drawUi(app);
            ImGui::Render();
            frames++;
            ImGuiContext& g = *ImGui::GetCurrentContext();
            for (const ImGuiStoragePair& p : g.DebugDrawIdConflictsHighlightSet.Data)
                if (p.val_i >= g.FrameCount - 1 && p.val_i > 0) { printf("tab %d frame %d: ID %08x used twice\n", tab, f, (unsigned)p.key); conflicts++; }
        }
    }
    CHECK(frames == 16, "drew %d frames", frames);
    CHECK(conflicts == 0, "%d ID conflicts", conflicts);
    CHECK(errorCount == 0, "%d ImGui errors", errorCount);
    ImGui::DestroyContext();
    return testSummary("kaalapp_ui_ids");
}
