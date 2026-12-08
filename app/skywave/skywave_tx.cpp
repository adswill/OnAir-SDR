// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Transmit: the microphone (dect2::AudioIn) or a WAV file as voice, and Morse keying, all handed to the engine.
#include "skywave_internal.h"
#include "dect2/audio/audioin.h"
#include "dect2/general/general_rx.h"
#include "dect2/insight/ham_heard.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/skywave/skywave_voice.h"
#include "dect2/ssdv/ssdv_audio.h"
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
bool gPtt = false, gKey = false, gFile = false;
bool gPttDone = false, gKeyDone = false;   // cut or failed while held: nothing until the button is released
std::atomic<bool> gSending{false}, gAbort{false};
std::thread gSender;
double gStart = 0, gKeyUp = 0, gFreq = 0;
float gPhase = 0, gLast = 0, gLevel = 0;
int gHeldFrame = 0;   // the last frame the transmit box asked for the carrier
sw::VoiceMod gVoice;
std::vector<float> gWav;   // the file being sent, at 8000 Hz
size_t gWavPos = 0;
std::chrono::steady_clock::time_point gWavStart;
std::string gMsg;   // why the last transmission did not start or was ended

// voice goes out the way the dial is being listened to
sw::VoiceMode voiceMode() {
    if (!st().split.id.empty() && st().split.mode == "fm") return sw::VoiceMode::Fm;
    switch (generalApiDemod()) {
    case dect2::GenLsb: return sw::VoiceMode::Lsb;
    case dect2::GenAm: case dect2::GenDsb: return sw::VoiceMode::Am;
    case dect2::GenNfm: case dect2::GenWfm: return sw::VoiceMode::Fm;
    default: return sw::VoiceMode::Usb;
    }
}

void begin(App& a, const char* mode, double bandwidthHz, const std::string& text = {}) {
    gMsg.clear();
    gFreq = txHz(a);
    gStart = ImGui::GetTime();
    sw::TxStart t;
    t.freqHz = gFreq; t.modeId = mode; t.sampleRate = 8000;
    t.bandwidthHz = bandwidthHz;
    t.powerW = std::min(st().setup.powerW, sw::limitsFor(gFreq).maxPowerW);
    t.text = text;
    if (!st().demo) sw::Client::instance().txStart(t);
}
void beginVoice(App& a) {
    gVoice = {};
    gVoice.mode = voiceMode();
    gLevel = 0;
    begin(a, sw::voiceModeId(gVoice.mode), sw::voiceBandwidthHz(gVoice.mode));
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
void send(const std::vector<std::complex<float>>& iq) {
    if (!iq.empty() && !st().demo) sw::Client::instance().txIq(iq.data(), iq.size());
}
void meter(float peak) { gLevel = std::max(std::min(peak, 1.f), gLevel * 0.97f); }

}  // namespace

bool transmitting() { return gPtt || gKey || gSending || gFile; }
bool sendingFile() { return gFile; }
bool talking() { return gPtt; }
float txLevel() { return gLevel; }
const std::string& txMessage() { return gMsg; }

void pttHold(App& a, bool down) {
    if (!down) gPttDone = false;
    else gHeldFrame = ImGui::GetFrameCount();
    if (down == gPtt || (down && (gPttDone || gKey || gSending || gFile))) return;
    if (down) {
        std::string err;
        if (!st().demo && !gMic.start(dect2::AudioIn::Mic, 8000, "", 0, err)) { gMsg = err.empty() ? tr("No microphone") : err; gPttDone = true; return; }
        gPtt = true; gPhase = 0; gKeyUp = 0;
        beginVoice(a);
    } else {
        gPtt = false;
        gMic.stop();
        end();
    }
}

void keyHold(App& a, bool down) {
    if (!down) gKeyDone = false;
    else gHeldFrame = ImGui::GetFrameCount();
    if (gPtt || gSending || gFile || (down && gKeyDone)) return;
    if (down && !gKey) { begin(a, "cw", 500); gKey = true; gKeyUp = 0; if (!st().demo) sw::Client::instance().txKey(true); return; }
    if (!gKey) return;
    if (down) { if (gKeyUp > 0 && !st().demo) sw::Client::instance().txKey(true); gKeyUp = 0; }
    else if (gKeyUp == 0) { gKeyUp = ImGui::GetTime(); if (!st().demo) sw::Client::instance().txKey(false); }
}

void sendFile(App& a, const std::string& path) {
    if (transmitting() || path.empty()) return;
    dect2::WavAudio w;
    std::string err;
    if (!dect2::readWavAudio(path, w, err)) { gMsg = err; return; }
    dect2::ExactResampler rs;
    if (!rs.configure(w.rate, 8000)) { gMsg = tr("This sample rate cannot be sent"); return; }
    std::vector<std::complex<float>> in(w.mono.begin(), w.mono.end()), out;
    in.resize(in.size() + (size_t)(w.rate * 0.05));   // lets the filter run out
    rs.process(in.data(), in.size(), out);
    gWav.clear();
    for (const auto& v : out) gWav.push_back(v.real());
    gWavPos = 0;
    gWavStart = std::chrono::steady_clock::now();   // not the frame clock: the file dialog stops the frames
    beginVoice(a);
    gFile = true;
}

void sendCw(App& a, const std::string& text) {
    if (transmitting() || text.empty()) return;
    joinSender();
    begin(a, "cw", 500, text);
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
    if (gPtt) { gPtt = false; gPttDone = true; gMic.stop(); end(); }
    if (gKey) { gKey = false; gKeyDone = true; end(); }
    if (gFile) { gFile = false; gWav.clear(); end(); }
    if (gSender.joinable()) { joinSender(); gSending = false; end(); }
}

void txPump(App&) {
    if (transmitting() && !st().demo) {   // refused or ended by the other side
        std::string why;
        if (sw::Client::instance().txCut(why)) { stopTx(); gMsg = why; addLog(why); }
    }
    if ((gPtt || gKey) && gKeyUp == 0 && ImGui::GetFrameCount() - gHeldFrame > 2) stopTx();   // the transmit box is gone
    if (gSender.joinable() && !gSending) { gSender.join(); end(); }
    if (gKey && gKeyUp > 0 && ImGui::GetTime() - gKeyUp > 1.0) { gKey = false; end(); }   // the carrier drops a second after the last element
    std::vector<std::complex<float>> out;
    if (gFile) {   // in real time, a tenth of a second ahead
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - gWavStart).count();
        const size_t due = std::min(gWav.size(), (size_t)((secs + 0.1) * 8000));
        float peak = 0;
        for (; gWavPos < due; gWavPos++) { peak = std::max(peak, std::fabs(gWav[gWavPos])); out.push_back(gVoice.push(gWav[gWavPos])); }
        meter(peak);
        send(out);
        if (gWavPos >= gWav.size()) { gFile = false; gWav.clear(); end(); }
        return;
    }
    if (!gPtt || !gMic.running()) return;
    float in[2 * 512], peak = 0;
    const float step = 8000.f / (float)std::max(1, gMic.sampleRate());   // 1 when the capture gives 8000 Hz itself
    for (int n; (n = gMic.readAvailable(in, 512)) > 0;)
        for (int i = 0; i < n; i++) {
            const float v = 0.5f * (in[2 * i] + in[2 * i + 1]);
            peak = std::max(peak, std::fabs(v));
            for (gPhase += step; gPhase >= 1.f; gPhase -= 1.f) out.push_back(gVoice.push(0.5f * (v + gLast)));
            gLast = v;
        }
    meter(peak);
    send(out);
}

}  // namespace skyui

const char* skyWhyNot(const dect2::skywave::Snapshot& k) {
    using L = dect2::skywave::LinkState;
    if (k.link == L::Starting || k.link == L::Connecting) return tr("Connecting");
    if (k.link != L::Online) return tr("Offline");
    if (k.canTransmit) return nullptr;
    static std::string s;
    s = tr("Listen only");
    if (!k.reason.empty()) s += std::string(": ") + tr(k.reason.c_str());
    return s.c_str();
}
