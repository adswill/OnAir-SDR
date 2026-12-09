// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "rx_panel.h"
#include "app_state.h"
#include "../gfx/waterfall.h"
#include "app_state.h"
#include "kaal_style.h"
#include "auto_rx.h"
#include "settings.h"
#include "kaalm_rx_ui.h"
#include "rx_view.h"
#include "perf_timers.h"
#include "multi_rx.h"
#include "overview_ui.h"
#include "shared_audio.h"
#include "stations_ui.h"
#include "../ui/freq_digits.h"
#include "dect2/kaal/kaal_rtl_input.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <memory>
#include <string>
#include <vector>

namespace {

struct Rx {
    dect2::KaalRtlInput in;
    dect2::KaalRtlConfig cfg;
    dect2::KaalRtlStatus st;
    dect2::KaalDecoderStatus last;
    std::vector<float> spec;
    uint64_t specSeq = 0;
    Waterfall wf;
    bool wfReady = false;
    gfx::Backend* backend = nullptr;
    char host[128] = "argon.simtx.net";
    int port = 1240;
    double mhz = 144.8;
    float gain = 30.f, ppm = 0.f, volume = 0.8f;
    bool muted = false;
    int slot = -1;
    std::string msg;
    double stepKhz = 12.5;
    bool autoTried = false;
    kaalapp::AutoReceiver* autoRx = nullptr;   // the decoder inside `in` when the single receiver is on
    kaalapp::AutoView view;
    bool record = false;
    bool lowHint = false;   // the typed frequency was below the tuner range and neither direct sampling nor an upconverter is set
    kaalapp::MultiKaalDecoder* multi = nullptr;   // the decoder inside `in` when the multi-station receiver is on (else null: the single decoder)
    std::vector<kaalapp::StationView> stations;
    kaalapp::MultiOptions lastOpt;
    bool optSent = false;
};
Rx& R() { static Rx r; return r; }

// Connects with the decoder the settings ask for: the multi-station one ("Find all stations" on) or the single one as before.
bool startRx(Rx& r, kaalapp::AppState& a, std::string& e) {
    const kaalapp::MultiSettings& ms = a.settings.multi;
    r.multi = nullptr; r.autoRx = nullptr; r.stations.clear(); r.optSent = false; r.view = kaalapp::AutoView();
    if (ms.useMulti()) {
        auto m = std::make_unique<kaalapp::MultiKaalDecoder>();
        r.multi = m.get();
        m->setDecoderFactory([] { auto d = std::make_unique<kaalapp::AutoReceiver>(); d->setAsync(true); return d; });
        std::shared_ptr<kaalapp::StationMixer> mx = m->mixer();
        kaalapp::SharedAudio::instance().setSource([mx](float* o, int n) { mx->pull(o, n); });
        r.in.setDecoder(std::move(m));
        r.cfg.sampleRate = ms.multiRateMsps * 1e6;
        if (!ms.lastCallsign.empty()) r.multi->preferCallsign(ms.lastCallsign);
    } else {
        kaalapp::SharedAudio::instance().setSource(nullptr);
        auto d = std::make_unique<kaalapp::AutoReceiver>();
        d->setAsync(true);
        r.autoRx = d.get();
        r.in.setDecoder(std::move(d));
        r.cfg.sampleRate = dect2::KaalRtlConfig().sampleRate;
    }
    r.cfg.host = r.host; r.cfg.port = r.port; r.cfg.freqHz = r.mhz * 1e6; r.cfg.gainDb = r.gain; r.cfg.ppm = r.ppm;
    r.cfg.directSampling = a.settings.rx.directSampling; r.cfg.upconverterHz = a.settings.rx.upconverterMhz * 1e6;
    if (!r.in.connect(r.cfg, e)) { r.multi = nullptr; r.autoRx = nullptr; return false; }
    std::error_code ec;
    const std::string dir = kaalapp::configDir() + "/recordings";
    std::filesystem::create_directories(dir, ec);
    if (r.multi) r.multi->setRecordDir(dir); else r.autoRx->setRecordDir(dir);
    r.record = false;
    r.in.decoder().setVolume(r.volume); r.in.decoder().setMuted(r.muted); r.in.decoder().setPlaySlot(r.slot);
    return true;
}

void tune(Rx& r) {
    std::string e;
    if (r.in.connected() && !r.in.setFrequency(r.mhz * 1e6, e)) r.msg = e;
}

void spectrumAndWaterfall(Rx& r, const kaalapp::AppState& app, float height) {
    rxview::In in;
    in.spec = &r.spec; in.wf = r.wfReady ? &r.wf : nullptr;
    in.centreHz = r.mhz * 1e6; in.spanHz = r.in.config().sampleRate; in.bwHz = r.view.bandwidthHz > 0 ? r.view.bandwidthHz : r.view.detectedWidthHz > 0 ? r.view.detectedWidthHz : rxview::channelBandwidthHz(app.settings);   // the real width of the locked signal (up to 46 kHz for the wide variants)
    in.boxHz = rxview::captureBoxHz(in.bwHz);
    in.cfoHz = r.last.cfoHz; in.stepHz = r.stepKhz * 1e3; in.state = r.in.connected() ? r.last.state : 0;
    in.stations = r.multi ? &r.stations : nullptr;
    in.minDb = r.wf.minDb; in.maxDb = r.wf.maxDb; in.height = height;
    const rxview::Out o = rxview::draw(in);
    int under = -1;
    if (o.tune && r.multi) under = r.multi->stationAt(o.newHz);   // the line moved onto a known station: hear it, keep the radio and every decoder as they are
    if (under >= 0) r.multi->selectStation(under);
    else if (o.tune) { r.mhz = std::min(2000.0, std::max(0.001, o.newHz / 1e6)); tune(r); }
    if (o.stepChanged) r.stepKhz = o.newStepHz / 1e3;
    if (o.pickId >= 0 && r.multi) r.multi->select(o.pickId);
}

void poll(Rx& r, kaalapp::AppState& a) {
    r.st = r.in.status();
    if (!r.in.connected()) {
        r.stations.clear();
        r.view = kaalapp::AutoView();
        if (kaalapp::AutoReceiver* d = kaalapp::kaalmRxDemo()) { r.view = d->view(); r.stations = kaalapp::kaalmRxDemoStations(); }   // developer: synthetic broadcast, no radio
        return;
    }
    {
        KAAL_PERF("rx poll: view()");
        if (r.multi) { kaalapp::AutoView v; r.view = r.multi->selectedView(v) ? v : kaalapp::AutoView(); }
        else if (r.autoRx) r.view = r.autoRx->view();
    }
    if (r.multi) {
        kaalapp::MultiSettings& ms = a.settings.multi;
        kaalapp::MultiOptions o;
        o.autoDetect = true; o.maxStations = ms.multiMax; o.monitorAll = ms.multiMonitorAll;
        if (!r.optSent || o.maxStations != r.lastOpt.maxStations || o.monitorAll != r.lastOpt.monitorAll) { r.multi->setOptions(o); r.lastOpt = o; r.optSent = true; }
        r.multi->setCentreHz(r.mhz * 1e6);
        r.stations = r.multi->stations();
        for (const auto& s : r.stations)
            if (s.selected && !s.callsign.empty() && ms.lastCallsign != s.callsign) ms.lastCallsign = s.callsign;   // remembered, and selected again when it reappears
    }
    const dect2::KaalDecoderStatus& s = r.st.rx;
    r.last = s;
    uint64_t seq = r.specSeq;
    KAAL_PERF("rx poll: spectrum+wf");
    if (r.in.spectrum(r.spec, seq)) {   // straight into r.spec (it keeps its storage): a new frame only when the input made one
        r.specSeq = seq;
        if (r.wfReady) {
            r.wf.fitRange(r.spec, r.wf.filled == 0);
            r.wf.offer(r.spec, ImGui::GetTime());
        }
    }
}

}  // namespace

void rxPanelSetBackend(gfx::Backend* b) { R().backend = b; kaalapp::kaalmRxSetBackend(b); }

void rxPanelShutdown() { R().in.disconnect(); }

void drawRxPanel(kaalapp::AppState& a) {
    Rx& r = R();
    kaalapp::RxSettings& rs = a.settings.rx;
    // No limit here: the server (a real radio or a simulator) decides what it can tune.
    const double lo = 0.001, hi = 2000.0;
    if (r.backend && !r.wfReady) { r.wf.init(r.backend); r.wfReady = true; }
    if (const char* ac = std::getenv("ONAIR_KAAL_RX_CONNECT"); ac && !r.in.connected() && !r.autoTried) {   // developer: connect at once to host:port (screenshots)
        r.autoTried = true;
        std::string h = ac; const size_t c = h.find(':');
        if (c != std::string::npos) { r.port = atoi(h.c_str() + c + 1); h.resize(c); }
        snprintf(r.host, sizeof r.host, "%s", h.c_str());
        std::string e; r.msg = startRx(r, a, e) ? "" : e;
    }
    { KAAL_PERF("rx poll"); poll(r, a); }
    KAAL_PERF("rx panel (all)");
    const bool on = r.in.connected();
    if (on || kaalapp::kaalmRxDemo()) a.live = true;   // the spectrum and the waterfall move by themselves
    const dect2::KaalDecoderStatus& s = r.last;
    const int stIdx = !on || s.state < 0 || s.state > 2 ? 0 : s.state;

    // the whole page scrolls when the window is too low; wide: radio, spectrum and the chosen service on the left, every service on the right
    ImGui::BeginChild("##rxpanel", ImVec2(0, 0), false);
    const std::vector<kaalapp::overview::Row> rows = kaalapp::overview::buildRows(kaalapp::overview::groupsFor(r.view, r.stations), kaalapp::overview::kMaxServices);
    auto applyPick = [&](int slot, int stationId) {   // a channel was clicked: its station first (multi receiver), then its slot
        const bool otherStation = r.multi && stationId >= 0 && stationId != r.multi->selectedId();
        if (otherStation) r.multi->selectStation(stationId);
        if (on && (otherStation || slot != r.view.selected)) r.in.decoder().setPlaySlot(slot);
        else if (!on && (stationId < 0 || stationId == 1) && slot != r.view.selected) { if (kaalapp::AutoReceiver* d = kaalapp::kaalmRxDemo()) d->setPlaySlot(slot); }
    };
    static float leftFrac = 0.58f;   // the splitter moves it
    const float pageW = ImGui::GetContentRegionAvail().x;
    const bool twoCols = pageW >= 1000.f;
    auto left = [&]() {
    // connection row: host, port, connect, status dot
    ImGui::BeginDisabled(on);
    ImGui::SetNextItemWidth(150);
    ImGui::InputText("##host", r.host, sizeof r.host);
    ImGui::SameLine(); ImGui::SetNextItemWidth(70);
    ImGui::InputInt("##port", &r.port, 0, 0);
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (!on) {
        if (ImGui::Button("Connect")) {
            std::string e;
            r.msg = startRx(r, a, e) ? "" : e;
        }
    } else if (ImGui::Button("Disconnect")) { r.in.disconnect(); r.multi = nullptr; r.autoRx = nullptr; r.view = kaalapp::AutoView(); }
    {
        const ImU32 dot = !on ? IM_COL32(130, 130, 130, 255) : stIdx == 2 ? IM_COL32(70, 220, 120, 255) : IM_COL32(240, 190, 60, 255);
        ImGui::SameLine();
        const ImVec2 q = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(q.x + 8, q.y + ImGui::GetFrameHeight() * 0.5f), 6.f, dot);
        ImGui::Dummy(ImVec2(18, ImGui::GetFrameHeight()));
        ImGui::SameLine();
        if (!r.msg.empty()) ImGui::TextColored(ImVec4(1.f, 0.6f, 0.3f, 1.f), "%s", r.msg.c_str());
        else ImGui::TextDisabled("%s", !r.st.message.empty() ? r.st.message.c_str() : on ? "Connected" : "Not connected");
    }

    // frequency readout: big digits (the main app's digit style), arrows over and under each digit, the wheel on a digit, click to type
    {
        long long hz = (long long)(r.mhz * 1e6 + 0.5);
        ImFont* big = kaalapp::bigFont();
        static bool typing = false, typeFocus = false;
        static float wheelAcc = 0.f;
        static int cur = -1;   // the typing cursor: the digit a number key replaces (follows the mouse, then moves right by itself)
        ImGui::TextDisabled("Frequency");
        if (big) ImGui::PushFont(big, 34.f);
        const float cw = ImGui::CalcTextSize("0").x + 6.f, dotW = ImGui::CalcTextSize(".").x + 4.f, th = ImGui::GetTextLineHeight();
        if (big) ImGui::PopFont();
        const int first = 3, last = 10;   // places 10^9 (1000 MHz) down to 10^2 (100 Hz): 0.0001 MHz
        const float arrowH = 14.f, pad = 8.f, unitW = ImGui::CalcTextSize("MHz").x + 10.f;
        const float boxW = pad * 2 + (float)(last - first + 1) * cw + dotW + unitW, boxH = pad * 2 + th + arrowH * 2;
        const ImVec2 o = ImGui::GetCursorScreenPos();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(o, ImVec2(o.x + boxW, o.y + boxH), IM_COL32(16, 18, 26, 255), 6.f);
        dl->AddRect(o, ImVec2(o.x + boxW, o.y + boxH), IM_COL32(120, 130, 160, 255), 6.f, 0, 1.5f);
        if (typing) {
            ImGui::SetCursorScreenPos(ImVec2(o.x + pad, o.y + boxH * 0.5f - ImGui::GetFrameHeight() * 0.5f));
            ImGui::SetNextItemWidth(boxW - pad * 2);
            const bool wasFocus = typeFocus;
            if (typeFocus) { ImGui::SetKeyboardFocusHere(); typeFocus = false; }
            double v = r.mhz;
            if (ImGui::InputDouble("##typemhz", &v, 0, 0, "%.4f", ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll)) {
                r.mhz = std::min(hi, std::max(lo, v)); tune(r); typing = false;
            } else if (!wasFocus && !ImGui::IsItemActive()) typing = false;
            if (ImGui::IsKeyPressed(ImGuiKey_Escape)) typing = false;
        } else {
            float x = o.x + pad;
            const float ty = o.y + pad + arrowH, mx = ImGui::GetIO().MousePos.x, my = ImGui::GetIO().MousePos.y;
            const bool inBox = mx >= o.x && mx < o.x + boxW && my >= o.y && my < o.y + boxH;
            if (inBox && cur >= first && !ImGui::GetIO().WantTextInput) {
                for (int k = 0; k < 10; k++)
                    if (ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_0 + k), false) || ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_Keypad0 + k), false)) {
                        const fdigits::TypeResult t = fdigits::typeOver(hz, cur, k, first, last);
                        r.mhz = fdigits::applyMhz(t.hz, 0, lo, hi); tune(r); hz = (long long)(r.mhz * 1e6 + 0.5); cur = t.next;
                    }
                if (ImGui::IsKeyPressed(ImGuiKey_Backspace) || ImGui::IsKeyPressed(ImGuiKey_LeftArrow)) cur = fdigits::moveCursor(cur, -1, first, last);
                if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) cur = fdigits::moveCursor(cur, 1, first, last);
            }
            if (!inBox) cur = -1;
            for (int i = first; i <= last; i++) {
                if (i == first + 4) x += dotW;   // the decimal point sits after the 10^6 place
                const long long place = fdigits::placeOf(i);
                ImGui::PushID(i);
                const bool leading = i < first + 3 && hz < place;   // leading zeros of the integer part are dimmed
                ImGui::SetCursorScreenPos(ImVec2(x, o.y + pad));
                if (ImGui::InvisibleButton("up", ImVec2(cw, arrowH))) { r.mhz = fdigits::applyMhz(hz, place, lo, hi); tune(r); }
                const bool upH = ImGui::IsItemHovered();
                ImGui::SetCursorScreenPos(ImVec2(x, ty + th));
                if (ImGui::InvisibleButton("dn", ImVec2(cw, arrowH))) { r.mhz = fdigits::applyMhz(hz, -place, lo, hi); tune(r); }
                const bool dnH = ImGui::IsItemHovered();
                const bool over = mx >= x && mx < x + cw && my >= o.y + pad && my < o.y + boxH - pad;
                if (over && (ImGui::GetIO().MouseDelta.x != 0.f || ImGui::GetIO().MouseDelta.y != 0.f || cur < first)) cur = i;
                if (inBox && cur == i) dl->AddRectFilled(ImVec2(x, ty + th + 1.f), ImVec2(x + cw, ty + th + 4.f), IM_COL32(90, 170, 255, 255));
                const float cx = x + cw * 0.5f;
                dl->AddTriangleFilled(ImVec2(cx - 5, o.y + pad + arrowH - 3), ImVec2(cx + 5, o.y + pad + arrowH - 3), ImVec2(cx, o.y + pad + 2), upH ? IM_COL32(255, 255, 255, 255) : IM_COL32(120, 130, 160, 255));
                dl->AddTriangleFilled(ImVec2(cx - 5, ty + th + 3), ImVec2(cx + 5, ty + th + 3), ImVec2(cx, ty + th + arrowH - 2), dnH ? IM_COL32(255, 255, 255, 255) : IM_COL32(120, 130, 160, 255));
                if (over && ImGui::GetIO().MouseWheel != 0.f) {
                    const int k = fdigits::wheelSteps(wheelAcc, ImGui::GetIO().MouseWheel);
                    if (k) { r.mhz = fdigits::applyMhz(hz, (long long)k * place, lo, hi); tune(r); hz = (long long)(r.mhz * 1e6 + 0.5); }
                }
                char d[2] = {(char)('0' + fdigits::digitAt(hz, i)), 0};
                if (big) ImGui::PushFont(big, 34.f);
                dl->AddText(ImVec2(x + (cw - ImGui::CalcTextSize(d).x) * 0.5f, ty), leading ? IM_COL32(110, 115, 130, 255) : IM_COL32(235, 240, 250, 255), d);
                if (big) ImGui::PopFont();
                ImGui::PopID();
                x += cw;
            }
            if (big) ImGui::PushFont(big, 34.f);
            dl->AddText(ImVec2(o.x + pad + 4.f * cw + 2.f, ty), IM_COL32(235, 240, 250, 255), ".");
            if (big) ImGui::PopFont();
            dl->AddText(ImVec2(x + 6.f, ty + th * 0.5f - ImGui::GetTextLineHeight() * 0.5f), IM_COL32(170, 180, 200, 255), "MHz");
            ImGui::SetCursorScreenPos(ImVec2(x, ty));
            if (ImGui::InvisibleButton("##typeit", ImVec2(unitW, th))) { typing = true; typeFocus = true; }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("Click to type a frequency");
        }
        ImGui::SetCursorScreenPos(o);
        ImGui::Dummy(ImVec2(boxW, boxH));
        ImGui::SameLine(0, 16);
        {   // the step: used by a click, the wheel and the ghost box on the spectrum
            static const double kStepsKhz[] = {0.1, 0.5, 1, 2.5, 5, 6.25, 8.33, 10, 12.5, 25, 50, 100};
            ImGui::BeginGroup();
            ImGui::TextDisabled("Step");
            ImGui::SetNextItemWidth(110);
            if (ImGui::BeginCombo("##step", fdigits::stepText(r.stepKhz * 1e3).c_str())) {
                for (double k : kStepsKhz) if (ImGui::Selectable(fdigits::stepText(k * 1e3).c_str(), std::fabs(k - r.stepKhz) < 0.005)) r.stepKhz = k;
                ImGui::EndCombo();
            }
            ImGui::TextDisabled("Click MHz to type");
            ImGui::EndGroup();
        }
    }
    if (a.expandAll) ImGui::SetNextItemOpen(true);
    const bool radioOpen = ImGui::CollapsingHeader("Radio settings");
    if (radioOpen) {   // HF: direct sampling (rtl_tcp command 0x09) or an upconverter in front of the radio
        const char* ds[] = {"Off", "I branch", "Q branch"};
        bool changed = false;
        ImGui::SetNextItemWidth(120);
        if (ImGui::BeginCombo("Direct sampling (HF)", ds[rs.directSampling])) {
            for (int i = 0; i < 3; i++) if (ImGui::Selectable(ds[i], rs.directSampling == i)) { rs.directSampling = i; changed = true; }
            ImGui::EndCombo();
        }
        ImGui::SameLine(); ImGui::SetNextItemWidth(110);
        ImGui::BeginDisabled(rs.directSampling != 0);
        if (ImGui::InputDouble("Converter offset (MHz)", &rs.upconverterMhz, 0, 0, "%.3f", ImGuiInputTextFlags_EnterReturnsTrue)) changed = true;
        ImGui::EndDisabled();
        if (changed) {
            a.settings.sanitize();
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
    if (radioOpen) {
    if (ImGui::SliderFloat("Gain (dB)", &r.gain, 0.f, 50.f, "%.1f") && on) { std::string e; r.in.setGain(r.gain, e); }
    ImGui::SameLine(); ImGui::SetNextItemWidth(80);
    if (ImGui::InputFloat("Frequency error (ppm)", &r.ppm, 0, 0, "%.1f", ImGuiInputTextFlags_EnterReturnsTrue) && on) { std::string e; r.in.setPpm(r.ppm, e); }
    }
    if (radioOpen) {   // multi-station receive: find every KAAL signal in the span (off: one decoder, as before)
        kaalapp::MultiSettings& ms = a.settings.multi;
        if (ImGui::Checkbox("Find all stations", &ms.multiAuto) && on && ms.multi) {   // the decoder changes: reconnect at once
            std::string e;
            r.in.disconnect();
            r.msg = startRx(r, a, e) ? "" : e;
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Look across the whole picture for stations and play any of them.\nOff: only the tuned frequency.");
        if (ms.useMulti()) {
            ImGui::SameLine(0, 14); ImGui::SetNextItemWidth(90);
            ImGui::InputInt("Most stations", &ms.multiMax, 1, 1);
            ms.multiMax = std::max(1, std::min(8, ms.multiMax));
            ImGui::SameLine(0, 14);
            ImGui::Checkbox("Hear all", &ms.multiMonitorAll);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("Also play the other stations, quieter.");
            if (r.multi) {
                ImGui::SameLine(0, 14);
                ImGui::TextDisabled("Load %.0f%%", r.multi->cpuLoad() * 100.0);
                const int ready = stationsui::warmCount(r.stations);
                if (ready > 0) { ImGui::SameLine(0, 14); ImGui::TextColored(ImVec4(0.45f, 0.86f, 0.55f, 1.f), "%d station%s ready", ready, ready == 1 ? "" : "s"); }
            }
        }
    }

    // spectrum + waterfall, then one line of status; the chosen service sits under them
    const float ovH = 0.f;
    const bool strip = r.multi && r.stations.size() > 1;
    const float stripH = strip ? stationsui::stripHeight((int)r.stations.size(), ImGui::GetContentRegionAvail().x, stationsui::kCardH + 2.f * stationsui::kGap) : 0.f;
    { KAAL_PERF("rx spectrum+waterfall"); spectrumAndWaterfall(r, a, std::max(150.f, ImGui::GetContentRegionAvail().y - 400.f - ovH - (strip ? stripH + 4.f : 0.f))); }
    kaalapp::drawSignalLine(r.view, on);
    if (strip) {
        KAAL_PERF("rx station strip");
        const stationsui::StripOut so = stationsui::drawStrip(r.stations, r.multi, r.backend, stripH);
        if (so.listenId >= 0) r.multi->selectStation(so.listenId);
        if (so.tuneId >= 0) {   // centre the box on this station: the radio retunes to it (the others are searched again)
            for (const auto& s : r.stations) if (s.id == so.tuneId) {
                if (!s.callsign.empty()) r.multi->preferCallsign(s.callsign);
                r.mhz = std::min(hi, std::max(lo, s.freqHz / 1e6)); tune(r);
            }
        }
    }

    {
        KAAL_PERF("rx on-air panel");
        kaalapp::OnAirIO io; io.volume = r.volume; io.muted = r.muted; io.record = r.record; io.rows = &rows;
        kaalapp::OnAirOut oo;
        kaalapp::drawOnAir(r.view, io, oo);
        r.volume = io.volume; r.muted = io.muted; r.record = io.record;
        if (on && oo.volumeChanged) r.in.decoder().setVolume(r.volume);
        if (on && oo.mutedChanged) r.in.decoder().setMuted(r.muted);
        if (on && oo.recordChanged) { if (r.multi) r.multi->setRecording(r.record); else if (r.autoRx) r.autoRx->setRecording(r.record); }
        if (oo.pickStation >= 0) applyPick(oo.pickStation, oo.pickStationId);
    }
    };
    auto services = [&](float h) {   // every service of the signal with its guide, no clicks needed
        ImGui::BeginChild("##services", ImVec2(0, h), ImGuiChildFlags_Borders);
        { ImFont* big = kaalapp::bigFont(); if (big) ImGui::PushFont(big, 20.f); ImGui::TextUnformatted("Services on this signal"); if (big) ImGui::PopFont(); }
        ImGui::TextDisabled("%zu service%s - click one to listen to it", rows.size(), rows.size() == 1 ? "" : "s");
        const kaalapp::overview::Pick pk = kaalapp::overview::drawServices(rows);
        if (pk.clicked) applyPick(pk.slot, pk.stationId);
        ImGui::EndChild();
    };
    if (twoCols) {
        const float h = ImGui::GetContentRegionAvail().y, sp = ImGui::GetStyle().ItemSpacing.x;
        const float lw = std::floor((pageW - 8.f - 2.f * sp) * leftFrac);
        ImGui::BeginChild("##rxleft", ImVec2(lw, h), false);
        left();
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::InvisibleButton("##rxsplit", ImVec2(8.f, h));   // drag to give one side more room
        if (ImGui::IsItemActive()) leftFrac = std::min(0.75f, std::max(0.40f, leftFrac + ImGui::GetIO().MouseDelta.x / pageW));
        if (ImGui::IsItemHovered() || ImGui::IsItemActive()) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        ImGui::SameLine();
        services(h);
    } else {   // a narrow window: the services under the rest
        left();
        services(520.f);
    }
    ImGui::EndChild();
}
