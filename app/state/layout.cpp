// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Per-mode window layout files. See layout.h.
#include "dect2/common/incognito.h"
#include "layout.h"
#include "../app.h"
#include "../platform/platform.h"
#include "../ui/table_widths.h"
#include "results_export.h"
#include "dect2/source/iq_record.h"
#include "imgui.h"
#include "imgui_internal.h"
#include <filesystem>
#include <system_error>

namespace {
std::string gCur;   // the ini file in use; empty before the first frame
std::string dirPath() { return plat::dataDir() + "/layouts"; }

// The dragged column widths of the tables (app/ui/table_widths.h): one setting for all modes, written only after a drag
void tableWidthsTick(const std::string& mode) {
    static bool loaded = false;
    if (!loaded) { loaded = true; tablew::restore(plat::basePrefs().getS("tableWidths", "")); }
    tablew::setMode(mode);
    if (tablew::takeChanged()) plat::basePrefs().setS("tableWidths", tablew::save());
}
}  // namespace

void layoutTick(App& a, bool enabled) {
    dockRegisterIni();   // the dock layout (ui2_dock.cpp) is kept in the same file
    ImGuiIO& io = ImGui::GetIO();
    std::string subId;
    if (const auto* sm = curSub(a)) subId = sm->id;
    const std::string file = layoutFileName(a.family, subId);
    tableWidthsTick(file);
    resexp::tableMenuTick(dect2::recordingModeId(a.engine.standardMode()), !a.touchUi);
    if (!enabled) { io.IniFilename = nullptr; gCur.clear(); return; }
    const std::string path = dirPath() + "/" + file;
    if (path == gCur) return;
    std::error_code ec;
    std::filesystem::create_directories(dirPath(), ec);
    if (!gCur.empty()) ImGui::SaveIniSettingsToDisk(gCur.c_str());   // the old mode's layout is kept before the new one is read
    ImGui::ClearIniSettings();
    gCur = path;
    ImGui::LoadIniSettingsFromDisk(gCur.c_str());
    io.IniFilename = gCur.c_str();   // ImGui rewrites it every few seconds while a window moved
}

void layoutSaveNow() {
    if (!gCur.empty()) ImGui::SaveIniSettingsToDisk(gCur.c_str());
}

void layoutReset() {
    tablew::reset();
    std::error_code ec;
    dect2::saveRemoveAll(dirPath(), ec);
    ImGui::ClearIniSettings();
    ImGui::GetIO().IniFilename = nullptr;
    gCur.clear();   // the next frame starts an empty file for the current mode
}
