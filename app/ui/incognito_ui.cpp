// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "incognito_ui.h"
#include "theme.h"
#include <cstdlib>
#include <cstring>
#include <string>
#include "imgui.h"
#include "imgui_internal.h"
#include "../i18n/i18n.h"
#include "../platform/platform.h"
#include "dect2/common/diag.h"
#include "dect2/common/incognito.h"
#include "dect2/net/netgate.h"

// the reason the core gives when a recorder refuses (dect2::incognito::kNoSave), listed for the translation files
[[maybe_unused]] static const char* const kNoSaveText = N_("Recording and saving are off in incognito.");
[[maybe_unused]] static const char* const kNoProgramText = N_("Opening other programs and web links is off in incognito.");

void incognitoArgs(int& argc, char** argv) {
    int n = 1;
    bool wanted = false;
    for (int i = 1; i < argc; i++) {
        if (std::strcmp(argv[i], "--incognito") == 0) wanted = true;
        else argv[n++] = argv[i];   // removed, so a start with only --incognito behaves like a plain start
    }
    if (argc > 0) { argc = n; argv[n] = nullptr; }
#ifndef __EMSCRIPTEN__
    dect2::incognito::removeStale();   // what a crashed incognito run left behind
    if (!wanted) return;
    dect2::netgate::set(true);
    std::string err;
    if (!dect2::incognito::begin(err)) {   // never carry on writing to the user's own files
        plat::showFatalError("OnAir SDR", ("Incognito mode could not start: " + err).c_str());
        std::exit(1);
    }
#endif
}

void incognitoMenuItem() {
#ifndef __EMSCRIPTEN__
    // greyed out inside an incognito window: one is already open
    if (ImGui::MenuItem(tr("New incognito window"), nullptr, false, !dect2::netgate::active())) {
        std::string err;
        if (!plat::spawnProgram(plat::exePath(), {"--incognito"}, err)) DIAG(675777, "The incognito window did not start (%s).", err.c_str());
    }
#endif
}

void incognitoBadge() {
    if (!dect2::netgate::active()) return;
    const ImGuiViewport* v = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(v->Pos.x + v->Size.x * 0.5f, v->Pos.y + 2.0f), ImGuiCond_Always, ImVec2(0.5f, 0.0f));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, pal::incognitoFill());
    ImGui::PushStyleColor(ImGuiCol_Text, pal::incognitoLabel());
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f, 2.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
    ImGui::Begin("##incognito", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove |
                 ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
    ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());
    ImGui::TextUnformatted(tr("INCOGNITO"));
    if (ImGui::IsWindowHovered()) ImGui::SetTooltip("%s", tr("OnAir reaches only this computer and your local network; web links, other programs, plugins, casting and location are off. Recording and saving are off, and settings, history and logs are thrown away when this window closes. Your operating system and radio drivers may keep records of their own, and a radio transmission is not hidden."));
    // a refused link or program is said here for a few seconds, whichever button asked
    static unsigned seen = 0;
    static double until = 0;
    if (const unsigned n = dect2::netgate::refusedPrograms(); n != seen) { seen = n; until = ImGui::GetTime() + 5.0; }
    if (ImGui::GetTime() < until) ImGui::TextUnformatted(tr(dect2::netgate::kNoProgram));
    ImGui::End();
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(2);
}
