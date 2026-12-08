// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Transmit any of OnAir's modes without leaving Skywave: pick it, say what to send, Send.
#include "skywave_internal.h"
#include "../panels/tx_api.h"
#include "../ui/kit/theme_tokens.h"
#include "dect2/skywave/skywave_txbox.h"
#include <algorithm>

namespace skyui {
namespace {
std::string gMode = "ft8", gFile, gError;
char gText[256] = {}, gDest[24] = {};
int gSound = 0;   // 0 microphone, 1 file, 2 test tone
}  // namespace

void txModesBox(App& a, bool can) {
    State& s = st();
    const dect2::TxModeSpec* m = dect2::txModeById(gMode);
    if (!m) m = &dect2::txModes().front();
    const bool busy = txapi::skywaveSending();
    ImGui::BeginDisabled(busy);
    ImGui::SetNextItemWidth(-1);
    if (ImGui::BeginCombo("##skymode", m->name, ImGuiComboFlags_HeightLarge)) {
        for (const auto& x : dect2::txModes())
            if (ImGui::Selectable(x.name, &x == m)) { m = &x; gMode = x.id; gFile.clear(); gError.clear(); }
        ImGui::EndCombo();
    }
    const sw::BoxFields f = sw::boxFields(*m);
    bool enter = false;
    if (f.dest) { ImGui::SetNextItemWidth(-1); ImGui::InputTextWithHint("##skyto", tr("To (callsign)"), gDest, sizeof gDest); }
    if (f.text) { ImGui::SetNextItemWidth(-1); enter = ImGui::InputTextWithHint("##skytext", tr("Message"), gText, sizeof gText, ImGuiInputTextFlags_EnterReturnsTrue); }
    if (f.sound) {
        ImGui::RadioButton(tr("Microphone"), &gSound, 0); ImGui::SameLine();
        ImGui::RadioButton(tr("File"), &gSound, 1); ImGui::SameLine();
        ImGui::RadioButton(tr("Tone"), &gSound, 2);
    }
    if (f.file || (f.sound && gSound == 1)) {
        ImGui::PushID("pick");
        if (ImGui::Button(tr("Choose a file"))) { const std::string p = openFileDialog(); if (!p.empty()) gFile = p; }
        ImGui::PopID();
        if (!gFile.empty()) { ImGui::SameLine(); ImGui::TextUnformatted(gFile.substr(gFile.find_last_of("/\\") + 1).c_str()); }
    }
    ImGui::EndDisabled();
    const ImVec2 big(-1, ImGui::GetFrameHeight() * 1.4f);
    ImGui::PushID("modes");
    if (busy || transmitting()) {   // transmitting(): voice or CW started on the other pages still runs
        if (busy) ImGui::TextColored(kit::tokens().error, tr("Sending %.0f s"), txapi::skywaveSeconds());
        if (ImGui::Button(tr("Stop"), big)) { if (busy) txapi::stop(a); else stopTx(); }
    } else {
        ImGui::BeginDisabled(!can);
        const bool press = ImGui::Button(tr("Send"), big);
        ImGui::EndDisabled();
        if ((press || enter) && can) {
            sw::BoxInputs in;
            in.callsign = s.setup.callsign;
            in.grid = s.setup.grid;
            in.text = gText; in.dest = gDest; in.file = gFile;
            in.audioSrc = gSound;
            in.freqHz = txHz(a);
            gError.clear();
            if (s.demo) gError = tr("Offline");
            else txapi::sendSkywave(a, sw::boxRequest(*m, in), std::min(s.setup.powerW, sw::limitsFor(in.freqHz).maxPowerW), gError);
        }
    }
    ImGui::PopID();
    const std::string why = !gError.empty() ? gError : txapi::lastError();
    if (!why.empty()) { ImGui::PushTextWrapPos(0); ImGui::TextColored(kit::tokens().error, "%s", tr(why.c_str())); ImGui::PopTextWrapPos(); }
    if (ImGui::SmallButton(tr("More settings"))) {
        txapi::selectMode(a, m->id);
        txapi::setFrequencyMhz(txHz(a) / 1e6);
        txOpenSkywave();
    }
}

}  // namespace skyui
