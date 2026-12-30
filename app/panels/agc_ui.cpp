// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The gain stages of the selected radio, whether auto gain may switch its amp, and the warning beside an amp that is on.
// The amp is off by default for everyone and auto gain never touches it unless the user allowed that for this radio (docs/auto-gain.md).
#include "../ui/panel_layout.h"
#include "../app.h"
#include <cmath>

using namespace dect2;

namespace {

std::string ampKey(const App& a) {
    if (a.devIdx < 0 || a.devIdx >= (int)a.devices.size()) return "";
    const DeviceInfo& d = a.devices[(size_t)a.devIdx];
    if (!d.isRadio() || !gainModelFor(d).ampSwitch) return "";
    const std::string rk = radioKeyOf(d);
    return rk.empty() ? "" : "agcamp." + rk;
}

} // namespace

GainModel agcModel(const App& a) {
    return gainModelFor(a.devices[(size_t)a.devIdx], adcBits());
}

bool agcAmpSwitchable(const App& a) { return !ampKey(a).empty(); }

bool agcAmpAllowed(App& a) {
    const std::string k = ampKey(a);
    if (k != a.agcAmpCtx) { a.agcAmpCtx = k; a.agcAmpAllow = !k.empty() && plat::prefs().getI(k.c_str(), 0) != 0; }
    return a.agcAmpAllow && !k.empty();
}

void agcAmpWarning(const App& a) {   // on a row of its own: the caller starts it
    if (!a.tune.ampOn) return;
    // a small warning mark and one short line; the whole story is in the tooltip
    panel::warnIcon();
    const bool hov1 = ImGui::IsItemHovered();
    ImGui::SameLine(0, 4 * gUi);
    ImGui::AlignTextToFramePadding();
    ImGui::PushTextWrapPos(0);   // a narrow panel: the line wraps instead of running off the edge
    ImGui::TextColored(pal::warnAmber(), "%s", tr("can be damaged by strong signals"));
    ImGui::PopTextWrapPos();
    if (hov1 || ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The amp can fry itself on strong signals while it is on. Leave it off unless the antenna is weak and nothing strong is near."));
}

