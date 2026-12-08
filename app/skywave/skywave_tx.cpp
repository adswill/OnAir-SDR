// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Transmit: the microphone through the transmitter's own capture (dect2::AudioIn), and Morse keying, both handed to the engine.
#include "skywave_internal.h"
#include "dect2/audio/audioin.h"
#include "dect2/insight/ham_heard.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <thread>

namespace skyui {
namespace {

dect2::AudioIn gMic;
bool gPtt = false, gKey = false;
std::atomic<bool> gSending{false}, gAbort{false};
std::thread gSender;
double gStart = 0, gKeyUp = 0, gFreq = 0;
float gPhase = 0, gLast = 0;
bool gFm = false;      // narrow FM for an FM repeater
float gAngle = 0;
float gHist[65] = {};   // the last audio samples, for the Hilbert filter

// one 8000 Hz audio sample to upper sideband baseband (a 65 tap Hilbert transformer)
std::complex<float> usb(float v) {
    std::copy(gHist + 1, gHist + 65, gHist);
    gHist[64] = v;
    float q = 0;
    for (int k = 1; k <= 31; k += 2) {
        const float w = 0.54f + 0.46f * std::cos(3.14159265f * k / 32);
        q += 2.f / (3.14159265f * k) * w * (gHist[32 - k] - gHist[32 + k]);
    }
    return {gHist[32], q};
}

void begin(App& a, const char* mode, const std::string& text = {}) {
    gFreq = txHz(a);
    gStart = ImGui::GetTime();
    sw::TxStart t;
    t.freqHz = gFreq; t.modeId = mode; t.sampleRate = 8000;
    t.bandwidthHz = std::string(mode) == "cw" ? 500 : std::string(mode) == "fm" ? 8000 : 3000;
    t.powerW = std::min(st().setup.powerW, sw::limitsFor(gFreq).maxPowerW);
    t.text = text;
    if (!st().demo) sw::Client::instance().txStart(t);
}
void end() {
    if (!st().demo) sw::Client::instance().txStop();
    char b[80];
    snprintf(b, sizeof b, "Transmitted %.0f s on %.3f MHz", ImGui::GetTime() - gStart, gFreq / 1e6);
    addLog(b);
}
void joinSender() {
    gAbort = true;
    if (gSender.joinable()) gSender.join();
    gAbort = false;
}

}  // namespace

bool transmitting() { return gPtt || gKey || gSending; }

void pttHold(App& a, bool down) {
    if (down == gPtt || (down && (gKey || gSending))) return;
    if (down) {
        if (!st().demo && !gMic.start(dect2::AudioIn::Mic, 8000, "", 0, st().error)) return;
        gPtt = true; gPhase = 0;
        begin(a, st().split.mode == "fm" && !st().split.id.empty() ? "fm" : "usb");
        gFm = st().split.mode == "fm" && !st().split.id.empty(); gAngle = 0;
    } else {
        gPtt = false;
        gMic.stop();
        end();
    }
}

void keyHold(App& a, bool down) {
    if (gPtt || gSending) return;
    if (down && !gKey) { begin(a, "cw"); gKey = true; gKeyUp = 0; if (!st().demo) sw::Client::instance().txKey(true); return; }
    if (!gKey) return;
    if (down) { if (gKeyUp > 0 && !st().demo) sw::Client::instance().txKey(true); gKeyUp = 0; }
    else if (gKeyUp == 0) { gKeyUp = ImGui::GetTime(); if (!st().demo) sw::Client::instance().txKey(false); }
}

void sendCw(App& a, const std::string& text) {
    if (gPtt || gKey || gSending || text.empty()) return;
    joinSender();
    begin(a, "cw", text);
    gSending = true;
    const bool demo = st().demo;
    const int unitMs = 1200 / std::clamp(st().wpm, 5, 40);   // PARIS timing
    gSender = std::thread([text, unitMs, demo] {
        auto wait = [&](int units) {
            for (int ms = units * unitMs; ms > 0 && !gAbort; ms -= 5) std::this_thread::sleep_for(std::chrono::milliseconds(std::min(ms, 5)));
        };
        for (char c : text) {
            if (gAbort) break;
            if (c == ' ') { wait(4); continue; }
            const std::string code = dect2::insight::morseOf((char)std::toupper((unsigned char)c));
            for (char e : code) {
                if (gAbort) break;
                if (!demo) sw::Client::instance().txKey(true);
                wait(e == '-' ? 3 : 1);
                if (!demo) sw::Client::instance().txKey(false);
                wait(1);
            }
            wait(2);
        }
        gSending = false;
    });
}

void stopTx() {
    if (gPtt) { gPtt = false; gMic.stop(); end(); }
    if (gKey) { gKey = false; end(); }
    if (gSender.joinable()) { joinSender(); gSending = false; end(); }
}

void txPump(App&) {
    if (gSender.joinable() && !gSending) { gSender.join(); end(); }
    if (gKey && gKeyUp > 0 && ImGui::GetTime() - gKeyUp > 1.0) { gKey = false; end(); }   // the carrier drops a second after the last element
    if (!gPtt || !gMic.running()) return;
    float in[2 * 512];
    std::vector<std::complex<float>> out;
    const float step = 8000.f / (float)std::max(1, gMic.sampleRate());   // 1 when the capture gives 8000 Hz itself
    for (int n; (n = gMic.readAvailable(in, 512)) > 0;)
        for (int i = 0; i < n; i++) {
            const float v = 0.5f * (in[2 * i] + in[2 * i + 1]);
            for (gPhase += step; gPhase >= 1.f; gPhase -= 1.f) {
                const float x = std::clamp(0.5f * (v + gLast), -1.f, 1.f);
                if (!gFm) { out.push_back(usb(x)); continue; }
                gAngle = std::remainder(gAngle + 6.2831853f * 2000.f * x / 8000.f, 6.2831853f);   // 2 kHz deviation fits 8 kS/s
                out.push_back(std::polar(1.f, gAngle));
            }
            gLast = v;
        }
    if (!out.empty()) sw::Client::instance().txIq(out.data(), out.size());
}

}  // namespace skyui
