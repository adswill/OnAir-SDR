// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "rx_panel.h"
#include "app_state.h"
#include "../gfx/waterfall.h"
#include "../ui/freq_digits.h"
#include "dect2/kaal/kaal_heard.h"
#include "dect2/kaal/kaal_rtl_input.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>

namespace {

struct Rx {
    dect2::KaalRtlInput in;
    dect2::KaalRtlConfig cfg;
    dect2::KaalHeardList heard;
    dect2::KaalRtlStatus st;
    dect2::KaalDecoderStatus last;
    std::vector<dect2::KaalSlotInfo> slots;
    std::vector<float> spec;
    uint64_t specSeq = 0;
    Waterfall wf;
    bool wfReady = false;
    gfx::Backend* backend = nullptr;
    char host[128] = "127.0.0.1";
    int port = 1234;
    double mhz = 144.8;
    float gain = 30.f, ppm = 0.f, volume = 0.8f;
    bool muted = false;
    int slot = -1;
    std::string msg;
    std::string text;       // the latest text the receiver decoded
    double stepKhz = 12.5;
    bool lowHint = false;   // the typed frequency was below the tuner range and neither direct sampling nor an upconverter is set
};
Rx& R() { static Rx r; return r; }

void tune(Rx& r) {
    std::string e;
    if (r.in.connected() && !r.in.setFrequency(r.mhz * 1e6, e)) r.msg = e;
}

void spectrumAndWaterfall(Rx& r) {
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float specH = 110.f, wfH = std::max(80.f, avail.y * 0.45f);
    const float w = std::max(100.f, avail.x);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 p = ImGui::GetCursorScreenPos();
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + specH), IM_COL32(12, 14, 20, 255));
    if (r.spec.size() > 1) {
        const float lo = r.wf.minDb, hi = r.wf.maxDb;
        std::vector<ImVec2> pts(r.spec.size());
        for (size_t i = 0; i < r.spec.size(); i++) {
            const float v = std::min(1.f, std::max(0.f, (r.spec[i] - lo) / (hi - lo)));
            pts[i] = ImVec2(p.x + w * (float)i / (float)(r.spec.size() - 1), p.y + specH * (1.f - v));
        }
        dl->AddPolyline(pts.data(), (int)pts.size(), IM_COL32(90, 220, 140, 255), 0, 1.f);
    }
    char lab[64];
    snprintf(lab, sizeof lab, "%.4f MHz  span %.0f kHz", r.mhz, r.in.config().sampleRate / 1e3);
    dl->AddText(ImVec2(p.x + 4, p.y + 2), IM_COL32(200, 200, 200, 255), lab);
    ImGui::Dummy(ImVec2(w, specH));
    p = ImGui::GetCursorScreenPos();
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + wfH), IM_COL32(0, 0, 0, 255));
    if (r.wfReady && r.wf.img && r.wf.filled > 0) {
        const float H = (float)Waterfall::H;
        const int a = r.wf.writeRow;                      // the newest row is at writeRow, older ones follow and wrap
        const float h1 = wfH * (float)(Waterfall::H - a) / H;
        dl->AddImage(r.wf.img->texture(), p, ImVec2(p.x + w, p.y + h1), ImVec2(0, a / H), ImVec2(1, 1));
        if (a > 0) dl->AddImage(r.wf.img->texture(), ImVec2(p.x, p.y + h1), ImVec2(p.x + w, p.y + wfH), ImVec2(0, 0), ImVec2(1, a / H));
    }
    ImGui::Dummy(ImVec2(w, wfH));
}

void poll(Rx& r) {
    r.st = r.in.status();
    if (!r.in.connected()) return;
    const dect2::KaalDecoderStatus& s = r.st.rx;
    r.last = s;
    if (s.beaconValid) {
        dect2::KaalHeardSample h;
        h.callsign = s.callsign; h.grid = s.grid; h.lat = s.lat; h.lon = s.lon; h.snrDb = s.snrDb;
        h.utc = (double)std::time(nullptr); h.frameNo = s.beacons;
        r.heard.observe(h);
    }
    if (!s.text.empty()) r.text = s.text;
    r.slots = r.in.decoder().slots();
    std::vector<float> sp;
    uint64_t seq = r.specSeq;
    if (r.in.spectrum(sp, seq)) {
        r.specSeq = seq;
        r.spec = sp;
        if (r.wfReady) {
            r.wf.fitRange(sp, r.wf.filled == 0);
            r.wf.offer(sp, ImGui::GetTime());
        }
    }
}

}  // namespace

void rxPanelSetBackend(gfx::Backend* b) { R().backend = b; }

void rxPanelShutdown() { R().in.disconnect(); }

void drawRxPanel(kaalapp::AppState& a) {
    Rx& r = R();
    kaalapp::RxSettings& rs = a.settings.rx;
    double lo = 24.0, hi = 1766.0;
    rs.range(lo, hi);
    if (r.backend && !r.wfReady) { r.wf.init(r.backend); r.wfReady = true; }
    poll(r);
    const bool on = r.in.connected();

    ImGui::BeginDisabled(on);
    ImGui::SetNextItemWidth(160);
    ImGui::InputText("Host", r.host, sizeof r.host);
    ImGui::SameLine(); ImGui::SetNextItemWidth(80);
    ImGui::InputInt("Port", &r.port, 0, 0);
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (!on) {
        if (ImGui::Button("Connect")) {
            r.cfg.host = r.host; r.cfg.port = r.port; r.cfg.freqHz = r.mhz * 1e6; r.cfg.gainDb = r.gain; r.cfg.ppm = r.ppm;
            r.cfg.directSampling = rs.directSampling; r.cfg.upconverterHz = rs.upconverterMhz * 1e6;
            std::string e;
            r.heard.clear(); r.text.clear();
            r.msg = r.in.connect(r.cfg, e) ? "" : e;
            if (r.msg.empty()) { r.in.decoder().setVolume(r.volume); r.in.decoder().setMuted(r.muted); r.in.decoder().setPlaySlot(r.slot); }
        }
    } else if (ImGui::Button("Disconnect")) r.in.disconnect();
    if (!r.msg.empty()) ImGui::TextColored(ImVec4(1.f, 0.6f, 0.3f, 1.f), "%s", r.msg.c_str());
    else if (!r.st.message.empty()) ImGui::TextDisabled("%s", r.st.message.c_str());

    // frequency: type MHz, or step with the buttons (the step arithmetic of the main app's digit readout)
    ImGui::SetNextItemWidth(150);
    if (ImGui::InputDouble("MHz", &r.mhz, 0, 0, "%.4f", ImGuiInputTextFlags_EnterReturnsTrue)) {
        r.lowHint = r.mhz < lo && !rs.directSampling && rs.upconverterMhz <= 0;
        r.mhz = std::min(hi, std::max(lo, r.mhz));
        tune(r);
    }
    ImGui::SameLine();
    const long long hz = (long long)(r.mhz * 1e6 + 0.5), stepHz = (long long)(r.stepKhz * 1e3);
    if (ImGui::Button("-")) { r.mhz = fdigits::applyMhz(hz, -stepHz, lo, hi); tune(r); }
    ImGui::SameLine();
    if (ImGui::Button("+")) { r.mhz = fdigits::applyMhz(hz, stepHz, lo, hi); tune(r); }
    ImGui::SameLine(); ImGui::SetNextItemWidth(90);
    ImGui::InputDouble("step kHz", &r.stepKhz, 0, 0, "%.1f");
    if (r.stepKhz < 0.1) r.stepKhz = 0.1;
    if (r.lowHint) ImGui::TextColored(ImVec4(1.f, 0.75f, 0.3f, 1.f), "Below 24 MHz needs Direct sampling or an upconverter");
    {   // HF: direct sampling (rtl_tcp command 0x09) or an upconverter in front of the radio
        const char* ds[] = {"Off", "I branch", "Q branch"};
        bool changed = false;
        ImGui::SetNextItemWidth(120);
        if (ImGui::BeginCombo("Direct sampling", ds[rs.directSampling])) {
            for (int i = 0; i < 3; i++) if (ImGui::Selectable(ds[i], rs.directSampling == i)) { rs.directSampling = i; changed = true; }
            ImGui::EndCombo();
        }
        ImGui::SameLine(); ImGui::SetNextItemWidth(110);
        ImGui::BeginDisabled(rs.directSampling != 0);
        if (ImGui::InputDouble("Upconverter offset (MHz)", &rs.upconverterMhz, 0, 0, "%.3f", ImGuiInputTextFlags_EnterReturnsTrue)) changed = true;
        ImGui::EndDisabled();
        if (changed) {
            a.settings.sanitize();
            rs.range(lo, hi);
            r.mhz = std::min(hi, std::max(lo, r.mhz));
            r.lowHint = false;
            if (on) {
                std::string e;
                r.in.setDirectSampling(rs.directSampling, e);
                r.in.setUpconverter(rs.upconverterMhz * 1e6, e);
                tune(r);
            }
        }
    }
    ImGui::SetNextItemWidth(160);
    if (ImGui::SliderFloat("Gain dB", &r.gain, 0.f, 50.f, "%.1f") && on) { std::string e; r.in.setGain(r.gain, e); }
    ImGui::SameLine(); ImGui::SetNextItemWidth(110);
    if (ImGui::InputFloat("ppm", &r.ppm, 0, 0, "%.1f", ImGuiInputTextFlags_EnterReturnsTrue) && on) { std::string e; r.in.setPpm(r.ppm, e); }

    spectrumAndWaterfall(r);

    const char* states[] = {"no input", "searching", "locked"};
    const dect2::KaalDecoderStatus& s = r.last;
    ImGui::Text("%s   carrier offset %+.0f Hz   SNR %.1f dB   frames ok %llu bad %llu", states[s.state < 0 || s.state > 2 ? 0 : s.state], s.cfoHz,
                (double)s.snrDb, (unsigned long long)s.framesOk, (unsigned long long)s.framesBad);
    if (!s.summary.empty()) ImGui::TextDisabled("%s", s.summary.c_str());

    if (ImGui::SliderFloat("Volume", &r.volume, 0.f, 1.f, "%.2f") && on) r.in.decoder().setVolume(r.volume);
    ImGui::SameLine();
    if (ImGui::Checkbox("Mute", &r.muted) && on) r.in.decoder().setMuted(r.muted);
    ImGui::SameLine(); ImGui::SetNextItemWidth(90);
    if (ImGui::InputInt("Slot", &r.slot, 1, 1)) {
        const int n = std::max(1, r.in.decoder().slotCount());
        r.slot = std::max(-1, std::min(n - 1, r.slot));
        if (on) r.in.decoder().setPlaySlot(r.slot);
    }
    ImGui::SameLine(); ImGui::TextDisabled("(-1: the first voice slot)");
    for (const auto& k : r.slots)
        ImGui::BulletText("slot %d: %s %s%s%s", k.index, k.profile.c_str(), k.talker.c_str(), k.voice ? " (voice)" : "", k.playing ? " (playing)" : "");

    ImGui::SeparatorText("Heard");
    if (ImGui::BeginTable("heard", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("Callsign"); ImGui::TableSetupColumn("Grid"); ImGui::TableSetupColumn("Frames");
        ImGui::TableSetupColumn("Best SNR"); ImGui::TableSetupColumn("Last heard");
        ImGui::TableHeadersRow();
        for (const auto& h : r.heard.entries()) {
            char t[16];
            const std::time_t tt = (std::time_t)h.lastUtc;
            std::strftime(t, sizeof t, "%H:%M:%S", std::gmtime(&tt));
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(h.callsign.c_str());
            ImGui::TableNextColumn(); ImGui::TextUnformatted(h.grid.c_str());
            ImGui::TableNextColumn(); ImGui::Text("%llu", (unsigned long long)h.count);
            ImGui::TableNextColumn(); ImGui::Text("%.1f dB", h.bestSnrDb);
            ImGui::TableNextColumn(); ImGui::Text("%s UTC", t);
        }
        ImGui::EndTable();
    }
    ImGui::SeparatorText("Text");
    ImGui::PushTextWrapPos(0);
    ImGui::TextUnformatted(r.text.c_str());
    ImGui::PopTextWrapPos();
}
