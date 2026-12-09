// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "tx_runner.h"
#include "dect2/audio/audioin.h"
#include "dect2/kaal/kaal_txgen.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace kaalapp {

std::string TxRunner::status() const { std::lock_guard<std::mutex> l(mu_); return status_; }

bool TxRunner::start(const Settings& s0, std::string& err) {
    if (running_) { err = "already sending"; return false; }
    if (th_.joinable()) th_.join();
    Settings s = s0;
    s.sanitize();
    dect2::TxRequest probe;
    if (!s.request(probe, err)) return false;
    const double rate = dect2::txListenerRate(s.link.sampleRateHz, 48000);
    stopReq_ = false; running_ = true; peak_ = 0; samples_ = 0; rate_ = rate;
    setStatus("connecting to " + s.link.host + ":" + std::to_string(s.link.port));
    th_ = std::thread([this, s, rate] { run(s, rate); });
    return true;
}

void TxRunner::stop() {
    stopReq_ = true;
    if (th_.joinable()) th_.join();
}

void TxRunner::run(Settings s, double rate) {
    auto fail = [&](const std::string& why) { setStatus(why); running_ = false; };
    dect2::TxRequest req;
    std::string err;
    if (!s.request(req, err)) return fail(err);
    // the speech: microphone, file, tone or silence, as 48 kHz stereo (the same source the main app's TX session uses)
    dect2::AudioIn in;
    {
        dect2::AudioIn::Kind k = dect2::AudioIn::Tone;
        if (req.audioSrc == 0) k = dect2::AudioIn::Mic;
        else if (req.audioSrc == 1) k = dect2::AudioIn::File;
        else if (req.audioSrc == 3) k = dect2::AudioIn::Silence;
        const std::string arg = k == dect2::AudioIn::Mic ? req.audioDevice : req.file;
        if (k == dect2::AudioIn::File && arg.empty()) return fail("no audio file was chosen");
        if (!in.start(k, 48000, arg, req.toneHz, err)) return fail("the audio source did not start: " + err);
    }
    req.pullAudio = [&in](float* st, int n) { return in.read(st, n); };
    auto gen = dect2::makeKaalTxGenerator(req, rate, err);
    if (!gen) return fail(err);
    auto sink = dect2::makeNetTxSink(s.link.net());
    dect2::TxTune tune;
    tune.sampleRate = rate;
    if (!sink->open(tune, err)) return fail(err);
    setStatus("sending to " + s.link.host + ":" + std::to_string(s.link.port) + " at " + std::to_string((long)rate) + " Hz");
    std::vector<dect2::cf32> buf(4096);
    while (!stopReq_) {
        gen->generate(buf.data(), buf.size());
        float pk = 0;
        for (auto& x : buf) {
            x *= s.tx.level;
            pk = std::max(pk, std::max(std::fabs(x.real()), std::fabs(x.imag())));
        }
        peak_ = pk;
        if (!sink->write(buf.data(), buf.size(), err)) { sink->close(); return fail(err); }
        samples_ = samples_.load() + (double)buf.size();
        if (gen->finished()) break;
    }
    sink->close();
    peak_ = 0;
    setStatus("stopped");
    running_ = false;
}

}  // namespace kaalapp
