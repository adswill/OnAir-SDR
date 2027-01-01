// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Choosing a receiver mode: selectMode(), the highlight and search tests on a kModes row, the search box of the
// mode drop-downs and the segmented mode selector of the top bar. The table itself is in mode_table.cpp.
// Search matches the name, the sub line, the blurb and the extra search words of a kModes row.
#include "view_switch.h"
#include "mode_picker_logic.h"
#include "input_map.h"
#include "../app.h"
#include "../state/presets_app.h"
#include "../state/tune_worker.h"
#include "mode_switch.h"
#include "dect2/engine/rate_choice.h"
#include "dect2/source/antenna_ports.h"
#include "dect2/hdr/hdr_rx.h"
#include "dect2/source/hamlib_link.h"
#include "dect2/source/iq_file.h"
#include <algorithm>
#include <cctype>
#include <memory>
#include <thread>
#include "toolbar_internal.h"
#include "ui_drive.h"


bool modeSwitchKeepsRadio(App& a, int oldFam, int oldDev) {
    if (!a.engine.running() || a.devIdx < 0 || a.devIdx >= (int)a.devices.size()) return false;
    const double curRate = a.engine.radioRate(), curBb = a.tune.basebandFilterHz;
    const DeviceInfo& d = a.devices[a.devIdx];
    modeswitch::Input in;
    in.running = true;
    in.liveRetune = d.isRadio() && d.kind != DeviceInfo::Hamlib;
    in.generalInvolved = isGeneralFamily(oldFam) || isGeneralFamily(a.family);
    in.sameRadio = a.devIdx == oldDev;
    a.tune.centerHz = a.freqMhz * 1e6;
    applyBandwidth(a);   // the new mode's rate and filter in a.tune
    in.curRateHz = curRate;
    in.newRateHz = deliveredRate(rateLimitsOf(d), a.tune.sampleRate);
    in.newMinRateHz = modeMinSampleRate(a);
    in.curBasebandHz = curBb; in.newBasebandHz = a.tune.basebandFilterHz;
    in.newCenterHz = a.tune.centerHz;
    in.radioMinHz = d.minFreqHz; in.radioMaxHz = d.maxFreqHz;
    return !modeswitch::restartNeeded(in);
}
void modeSwitchRetune(App& a) {
    tunework::discard(a.engine);
    a.tune.centerHz = a.freqMhz * 1e6;
    applyBandwidth(a);
    a.engine.setStandard(engineStd(a));
    retuneDial(a);
    savePrefs(a);
    a.smooth.clear(); a.peak.clear(); a.lastSeq = 0;
}

void selectMode(App& a, int fam, const char* subId) {
    if (txViewFlag()) { txSelectMode(a, fam, subId); return; }
    if (int k = 0; autodetRow(subId, &k)) { autodetSelect(a, k); return; }   // "TV (auto)", "Digital voice (auto)"
    autodetCancel(a);   // any other row: the automatic mode ends
    modeRecordRecent(a, fam, subId);   // the Mode Browser's Recent tab
    const int sub = subIndexOf(subId);
    if (fam == a.family && (sub == a.sub || !sub)) return;
    // Switch in one action: stop the old decoder before updating the mode, then
    // restart using the new mode's own frequency, sample rate and bandwidth.
    const bool wasRunning = a.engine.running();
    if (wasRunning && a.engine.recordingStats().active) { a.engine.log("stop the recording before switching mode"); return; }   // stopping the radio would end it
    // #651: keep the frequency the radio is on (Shift-click, or "Keep frequency" in the Mode Browser): the decoder is chosen for the signal being heard
    const bool keepFreq = ImGui::GetIO().KeyShift || plat::prefs().getB("modeKeepFreq", false);   // Settings > General: Keep the frequency when changing mode (same pref)
    const double keepMhz = a.freqMhz;
    const int oldFam = a.family, oldDev = a.devIdx;
    const bool maybeLive = wasRunning && (isGeneralFamily(oldFam) || isGeneralFamily(fam));   // General <-> decoder: the radio may keep running
    if (wasRunning && !maybeLive) { tunework::discard(a.engine); a.engine.stop(); }
    setMode(a, fam, sub);
    presetsapp::applyModeDefault(a);   // the mode's default preset, when the user set one
    firstBandPick(a);                 // E9: a shortwave mode's first opening goes to a band that is open now
    if (keepFreq && fam >= 6 && keepMhz > 0) a.freqMhz = keepMhz;   // before a radio is picked: it judges the frequency kept
    radioAutoPick(a);   // another free radio when this one cannot do the mode (#868: not when the radio is kept)
    const bool live = maybeLive && modeSwitchKeepsRadio(a, oldFam, oldDev);
    if (maybeLive && !live) { tunework::discard(a.engine); a.engine.stop(); }
    savePrefs(a);
    if (live) { a.engine.log("switching receiver mode (radio keeps running)"); modeSwitchRetune(a); }
    else if (wasRunning) {
        a.engine.log("switching receiver mode");
        startReceiver(a);
        // the skimmers (CW 34, PSK 36) read a whole window around the dial: with the frequency kept the signal on the dial is the one to
        // hear and show, not the strongest one next to it (#651: CW on 14010 played the signal at 14008)
        if (keepFreq && keepMhz > 0 && a.engine.running()) {
            if (fam == 34) a.engine.cw().setFocusHz(0);
            else if (fam == 36) a.engine.psk().setFocusHz(0);
        }
    }
}
bool modeSelected(const App& a, const ModeDef& m) {
    if (txViewFlag()) return txModeHighlighted(m);
    if (int k = 0; autodetRow(m.subId, &k)) return autodetActive(a, k);
    return m.family == a.family && (!m.subId || subIndexOf(m.subId) == a.sub);
}
bool modeMatches(const ModeDef& m, const char* q) {
    if (!q || !*q) return true;
    auto z = [](const char* t) { return std::string(t ? t : ""); };
    const std::string head = z(m.name) + " " + z(m.sub) + " " + (m.sub ? z(tr(m.sub)) : std::string()) + " " + z(m.keys) + " " + modepick::squash(z(m.name) + z(m.sub));
    return modepick::score(z(m.name), head, z(m.blurb), q) >= 0;
}
// a search box at the top of a mode drop-down; returns the query
int modeKeyIndex(const App& a, int k) {
    std::vector<int> listed;
    for (int g = 0; g < kNumGroups; g++) for (int i = 0; i < kNumModes; i++) if (kModes[i].group == g && modeListed(a, kModes[i])) listed.push_back(i);
    std::vector<std::string> names;
    for (const auto& m : allModes()) names.push_back(m.name);
    return inputmap::modeForKey(inputmap::settings(), k, names, listed);
}

bool modeKeyMenu(const App& a, const ModeDef& m, bool hovered) {
    if (hovered && ImGui::IsMouseReleased(ImGuiMouseButton_Right)) ImGui::OpenPopup("##modekeys");
    if (!ImGui::IsPopupOpen("##modekeys")) return false;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8 * gUi, 6 * gUi));   // the mode lists draw their rows without any
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8 * gUi, 4 * gUi));
    const bool shown = ImGui::BeginPopup("##modekeys");
    if (shown) {
        inputmap::Settings& s = inputmap::settings();
        ImGui::TextUnformatted(tr(m.name));
        ImGui::TextDisabled("%s", tr("Put on key"));
        for (int k = 0; k < inputmap::kModeKeys; k++) {
            const std::string key = inputmap::shortcut((inputmap::Action)((int)inputmap::Action::Mode1 + k));
            const int now = modeKeyIndex(a, k);
            const bool here = s.modeName[k] == m.name;
            ImGui::PushID(k);
            if (ImGui::MenuItem(key.empty() ? tr("not set") : key.c_str(), now >= 0 ? tr(kModes[now].name) : "", here)) {
                s.modeName[k] = here ? "" : m.name;   // a second click takes it off: the key follows the mode list again
                inputmap::save();
            }
            ImGui::PopID();
        }
        ImGui::EndPopup();
    }
    ImGui::PopStyleVar(2);
    return shown;
}

const char* modeSearchBox() {
    static char q[64] = "";
    if (ImGui::IsWindowAppearing()) { q[0] = 0; ImGui::SetKeyboardFocusHere(); }
    ImGui::SetNextItemWidth(-1);
    ImGui::InputTextWithHint("##modeq", tr("search (FT8, LoRa, APRS...)"), q, sizeof q);
    return q;
}
