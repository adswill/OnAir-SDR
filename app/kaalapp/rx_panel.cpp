// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "rx_panel.h"
#include "app_state.h"
#include "../gfx/waterfall.h"
#include "app_state.h"
#include "kaal_style.h"
#include "kaalm_rx.h"
#include "kaalm_rx_ui.h"
#include "rx_view.h"
#include "multi_rx.h"
#include "stations_ui.h"
#include "../ui/freq_digits.h"
#include "dect2/kaal/kaal_heard.h"
#include "dect2/kaal/kaal_rtl_input.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>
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
    dect2::KaalHeardList heard;
    dect2::KaalRtlStatus st;
    dect2::KaalDecoderStatus last;
    std::vector<dect2::KaalSlotInfo> slots;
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
    std::string text;       // the latest text the receiver decoded
    double stepKhz = 12.5;
    bool autoTried = false;
    int mode = 1;           // 0 voice and data, 1 music (the default)
    kaalapp::KaalmRx* kmx = nullptr;   // the KAAL-M controller while it is the input's decoder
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
    r.multi = nullptr; r.kmx = nullptr; r.stations.clear(); r.optSent = false;
    if (r.mode == 1) {   // KAAL-M (music)
        auto d = std::make_unique<kaalapp::KaalmRx>();
        r.kmx = d.get();
        r.in.setDecoder(std::move(d));
        r.cfg.sampleRate = dect2::KaalRtlConfig().sampleRate;
    } else if (ms.useMulti()) {
        auto m = std::make_unique<kaalapp::MultiKaalDecoder>();
        r.multi = m.get();
        r.in.setDecoder(std::move(m));
        r.cfg.sampleRate = ms.multiRateMsps * 1e6;
        if (!ms.lastCallsign.empty()) r.multi->preferCallsign(ms.lastCallsign);
    } else {
        r.in.setDecoder(dect2::makeKaalVoiceDecoder());
        r.cfg.sampleRate = dect2::KaalRtlConfig().sampleRate;
    }
    r.cfg.host = r.host; r.cfg.port = r.port; r.cfg.freqHz = r.mhz * 1e6; r.cfg.gainDb = r.gain; r.cfg.ppm = r.ppm;
    r.cfg.directSampling = a.settings.rx.directSampling; r.cfg.upconverterHz = a.settings.rx.upconverterMhz * 1e6;
    r.heard.clear(); r.text.clear();
    if (!r.in.connect(r.cfg, e)) { r.multi = nullptr; r.kmx = nullptr; return false; }
    kaalapp::kaalmRxAttach(r.kmx);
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
    in.centreHz = r.mhz * 1e6; in.spanHz = r.in.config().sampleRate; in.bwHz = r.mode == 1 && kaalapp::kaalmRxBoxBandwidthHz() > 0 ? kaalapp::kaalmRxBoxBandwidthHz() : rxview::channelBandwidthHz(app.settings); in.boxHz = rxview::captureBoxHz(in.bwHz);
    in.cfoHz = r.last.cfoHz; in.stepHz = r.stepKhz * 1e3; in.state = r.in.connected() ? r.last.state : 0;
    in.stations = r.multi ? &r.stations : nullptr;
    in.minDb = r.wf.minDb; in.maxDb = r.wf.maxDb; in.height = height;
    const rxview::Out o = rxview::draw(in);
    if (o.tune) { r.mhz = std::min(2000.0, std::max(0.001, o.newHz / 1e6)); tune(r); }
    if (o.stepChanged) r.stepKhz = o.newStepHz / 1e3;
    if (o.pickId >= 0 && r.multi) r.multi->select(o.pickId);
}

void poll(Rx& r, kaalapp::AppState& a) {
    r.st = r.in.status();
    if (!r.in.connected()) { r.stations.clear(); return; }
    if (r.multi) {
        kaalapp::MultiSettings& ms = a.settings.multi;
        kaalapp::MultiOptions o;
        o.autoDetect = true; o.maxStations = ms.multiMax; o.monitorAll = ms.multiMonitorAll;
        if (!r.optSent || o.maxStations != r.lastOpt.maxStations || o.monitorAll != r.lastOpt.monitorAll) { r.multi->setOptions(o); r.lastOpt = o; r.optSent = true; }
        r.multi->setCentreHz(r.mhz * 1e6);
        r.stations = r.multi->stations();
        for (const auto& s : r.stations) {
            if (s.callsign.empty()) continue;
            dect2::KaalHeardSample h;
            h.callsign = s.callsign; h.grid = s.grid; h.snrDb = s.snrDb;
            h.utc = (double)std::time(nullptr); h.frameNo = 0;
            r.heard.observe(h);
            if (s.selected && ms.lastCallsign != s.callsign) ms.lastCallsign = s.callsign;   // remembered, and selected again when it reappears
        }
    }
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
    if (const char* em = std::getenv("ONAIR_KAAL_RX_MODE"); em && !r.autoTried && !r.in.connected()) r.mode = atoi(em) == 1 ? 1 : 0;   // developer: start in music mode
    if (r.mode == 1 && !r.in.connected()) { if (kaalapp::KaalmRx* d = kaalapp::kaalmRxDemo()) kaalapp::kaalmRxAttach(d); }   // developer: synthetic broadcast, no radio
    poll(r, a);
    const bool on = r.in.connected();
    const char* states[] = {"No signal", "Searching", "Locked"};
    const dect2::KaalDecoderStatus& s = r.last;
    const int stIdx = !on || s.state < 0 || s.state > 2 ? 0 : s.state;

    // the whole panel scrolls when the window is too low for the spectrum, the stations strip and the lists
    ImGui::BeginChild("##rxpanel", ImVec2(0, 0), false);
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
    } else if (ImGui::Button("Disconnect")) { r.in.disconnect(); kaalapp::kaalmRxAttach(nullptr); r.kmx = nullptr; }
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

    {   // the receiver: the old KAAL voice receiver or KAAL-M music (switching while connected reconnects with the other one)
        int m = r.mode;
        ImGui::TextDisabled("Receive");
        ImGui::SameLine(); ImGui::RadioButton("Music", &m, 1);
        ImGui::SameLine(); ImGui::RadioButton("Voice and data", &m, 0);
        if (m != r.mode) {
            const bool was = r.in.connected();
            if (was) r.in.disconnect();
            r.mode = m; r.text.clear(); r.heard.clear(); r.kmx = nullptr; kaalapp::kaalmRxAttach(nullptr);
            if (was) { std::string e; r.msg = startRx(r, a, e) ? "" : e; }
        }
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
    if (r.mode == 0) {
        ImGui::SetNextItemWidth(110);
        if (ImGui::SliderFloat("Volume", &r.volume, 0.f, 1.f, "%.2f") && on) r.in.decoder().setVolume(r.volume);
        ImGui::SameLine();
        if (ImGui::Checkbox("Mute", &r.muted) && on) r.in.decoder().setMuted(r.muted);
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
            }
        }
    }

    // spectrum + waterfall: most of the height; the lower part keeps room for the stations strip, the status strip and the lists
    const bool strip = r.multi && !r.stations.empty();
    const float stripH = strip ? stationsui::stripHeight((int)r.stations.size(), ImGui::GetContentRegionAvail().x, 2.f * (stationsui::kCardH + stationsui::kGap) + stationsui::kGap) : 0.f;
    spectrumAndWaterfall(r, a, r.mode == 1 ? 150.f : std::max(strip ? 170.f : 200.f, ImGui::GetContentRegionAvail().y - 230.f - (strip ? stripH + 4.f : 0.f)));
    if (strip) {
        const stationsui::StripOut so = stationsui::drawStrip(r.stations, r.multi, r.backend, stripH);
        if (so.listenId >= 0) r.multi->select(so.listenId);
        if (so.tuneId >= 0) {   // centre the box on this station: the radio retunes to it (the others are searched again)
            for (const auto& s : r.stations) if (s.id == so.tuneId) {
                if (!s.callsign.empty()) r.multi->preferCallsign(s.callsign);
                r.mhz = std::min(hi, std::max(lo, s.freqHz / 1e6)); tune(r);
            }
        }
    }

    if (r.mode == 1) { kaalapp::drawKaalmRx(a); ImGui::EndChild(); return; }

    // status strip
    ImGui::Text("%s", states[stIdx]);
    ImGui::SameLine(0, 16); ImGui::TextDisabled("SNR"); ImGui::SameLine(); ImGui::Text("%.1f dB", (double)s.snrDb);
    ImGui::SameLine(0, 16); ImGui::TextDisabled("Offset"); ImGui::SameLine(); ImGui::Text("%+.0f Hz", s.cfoHz);
    ImGui::SameLine(0, 16); ImGui::TextDisabled("Frames"); ImGui::SameLine(); ImGui::Text("%llu ok, %llu bad", (unsigned long long)s.framesOk, (unsigned long long)s.framesBad);
    if (!s.summary.empty()) { ImGui::SameLine(0, 16); ImGui::TextDisabled("%s", s.summary.c_str()); }
    ImGui::SetNextItemWidth(130);
    if (ImGui::InputInt("Channel", &r.slot, 1, 1)) {
        const int n = std::max(1, r.in.decoder().slotCount());
        r.slot = std::max(-1, std::min(n - 1, r.slot));
        if (on) r.in.decoder().setPlaySlot(r.slot);
    }
    ImGui::SameLine(); ImGui::TextDisabled("(-1: the first voice channel)");
    for (const auto& k : r.slots) {
        ImGui::SameLine(0, 14);
        ImGui::Text("[%d] %s %s%s%s", k.index, k.profile.c_str(), k.talker.c_str(), k.voice ? " voice" : "", k.playing ? " playing" : "");
    }

    // heard callsigns | text, in two columns
    if (ImGui::BeginTable("cols", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("Heard", ImGuiTableColumnFlags_WidthStretch, 1.4f);
        ImGui::TableSetupColumn("Text", ImGuiTableColumnFlags_WidthStretch, 1.f);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::SeparatorText("Heard");
        if (ImGui::BeginTable("heard", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("Callsign"); ImGui::TableSetupColumn("Grid"); ImGui::TableSetupColumn("SNR"); ImGui::TableSetupColumn("Last heard");
            ImGui::TableHeadersRow();
            for (const auto& h : r.heard.entries()) {
                char t[16];
                const std::time_t tt = (std::time_t)h.lastUtc;
                std::strftime(t, sizeof t, "%H:%M:%S", std::gmtime(&tt));
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextUnformatted(h.callsign.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(h.grid.c_str());
                ImGui::TableNextColumn(); ImGui::Text("%.1f dB", h.bestSnrDb);
                ImGui::TableNextColumn(); ImGui::Text("%s UTC", t);
            }
            ImGui::EndTable();
        }
        ImGui::TableNextColumn();
        ImGui::SeparatorText("Text");
        ImGui::PushTextWrapPos(0);
        ImGui::TextUnformatted(r.text.c_str());
        ImGui::PopTextWrapPos();
        ImGui::EndTable();
    }
    ImGui::EndChild();
}
