// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "Reset this mode" (the mode's section on the left): frequency, bandwidth and sample rate back to the mode's defaults, with an Undo for
// 12 seconds above the tabs, where the note of a mode's first start is shown too.
#include "app.h"
#include "state/presets_app.h"
#include <cstdio>
#include <string>

namespace {

struct Undo {
    bool have = false;
    double until = 0;
    int rx = 0, device = -1, kind = -1;
    std::string board, serial, name;
    std::string what, family;         // the note ("Auto setup: ...") and the mode it belongs to
    dect2::presets::Preset preset;    // frequency, rate, bandwidth, gain
    RxWidthSnap width;
    bool agcOn = false;
};
Undo gUndo;

bool hasRadioRunning(const App& a) { return a.devIdx >= 0 && a.devIdx < (int)a.devices.size(); }

// Reset also captures AGC and the RF amplifier. Do not apply those settings
// to another receiver or a different radio at the same index after a rescan.
bool canUndo(const App& a) {
    if (!gUndo.have || gUndo.rx != a.rxId || gUndo.device != a.devIdx || !hasRadioRunning(a)) return false;
    const auto& d = a.devices[(size_t)a.devIdx];
    return gUndo.kind == (int)d.kind && gUndo.board == d.board && gUndo.serial == d.serial &&
           gUndo.name == d.name && gUndo.family == presetsapp::modeKey(a);
}

void snapshot(App& a, const char* what) {
    gUndo = Undo{};
    followRadioGain(a);   // a radio chosen in this frame must own the gains before they are captured
    gUndo.have = true;
    gUndo.until = ImGui::GetTime() + 12;
    gUndo.what = what;
    const auto& d = a.devices[(size_t)a.devIdx];
    gUndo.rx = a.rxId; gUndo.device = a.devIdx; gUndo.kind = (int)d.kind;
    gUndo.board = d.board; gUndo.serial = d.serial; gUndo.name = d.name;
    gUndo.family = presetsapp::modeKey(a);
    gUndo.preset = presetsapp::capture(a, "undo");
    gUndo.width = rxWidthSnapshot(a);
    gUndo.agcOn = a.agcOn;
}

void doUndo(App& a) {
    if (!canUndo(a)) { gUndo.have = false; return; }
    a.agcOn = gUndo.agcOn;
    rxWidthRestore(a, gUndo.width);
    presetsapp::apply(a, gUndo.preset);
    gUndo.have = false;
}

}  // namespace

void resetThisMode(App& a) {
    if (!hasRadioRunning(a)) return;
    snapshot(a, tr("Mode reset to its defaults"));
    if (rxWidthIsCustom(a)) rxWidthReset(a);
    presetsapp::resetModeToDefaults(a);
}

void modeResetButton(App& a) {
    if (!hasRadioRunning(a)) return;
    if (ImGui::Button(tr("Reset this mode"))) resetThisMode(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Put this mode's frequency, bandwidth and sample rate back to its defaults. Other modes and your other settings stay as they are."));
}

// Above the tabs of every mode; nothing (and no empty row) while there is nothing to say.
void modeActionBar(App& a) {
    navaidFetchTick(a);
    if (gUndo.have && ImGui::GetTime() >= gUndo.until) gUndo.have = false;
    if (canUndo(a)) {
        ImGui::PushID("##modeactions");
        const std::string note = ellipsize(gUndo.what, 260 * gUi);
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", tr(note.c_str()));
        if (note != gUndo.what && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", gUndo.what.c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Undo"))) doUndo(a);
        ImGui::PopID();
    }
    firstStartHint(a);   // what the first Start of a mode did, with its undo
}
