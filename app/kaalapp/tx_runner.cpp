// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "tx_runner.h"
#include "dect2/audio/audioin.h"
#include "dect2/kaal/kaal_txgen.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace kaalapp {

namespace {

// The beacon identity of a request while a song list plays: the slot's callsign, and "service: now playing" as the text
void applySlot(dect2::TxRequest& req, const Settings& s, const PlaylistStatus& st) {
    const SlotConfig& sc = s.slots[0];
    if (!sc.callsign.empty()) req.callsign = cutText(sc.callsign, 9);   // the beacon carries 9 characters
    const std::string text = beaconTextFor(serviceNameFor(sc, st.cur.path, st.cur.title), nowPlayingFor(st.cur.path, st.cur.title));
    if (!text.empty()) req.text = text;
}

}  // namespace

PlaylistStatus TxRunner::playlistStatus() const {
    std::shared_ptr<PlaylistSource> p;
    { std::lock_guard<std::mutex> l(mu_); p = pl_; }
    return p ? p->status() : PlaylistStatus();
}
void TxRunner::skip() { std::shared_ptr<PlaylistSource> p; { std::lock_guard<std::mutex> l(mu_); p = pl_; } if (p) p->skip(); }
void TxRunner::previous() { std::shared_ptr<PlaylistSource> p; { std::lock_guard<std::mutex> l(mu_); p = pl_; } if (p) p->previous(); }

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

void TxRunner::stop() { stopReq_ = true; }

void TxRunner::run(Settings s, double rate) {
    auto fail = [&](const std::string& why) { { std::lock_guard<std::mutex> l(mu_); pl_.reset(); } setStatus(why); running_ = false; };
    dect2::TxRequest req;
    std::string err;
    if (!s.request(req, err)) return fail(err);
    // the speech: microphone, file, tone or silence, as 48 kHz stereo (the same source the main app's TX session uses)
    dect2::AudioIn in;
    std::shared_ptr<PlaylistSource> pl;   // slot A's song list replaces the single file when there is one
    if (req.audioSrc == 1 && !s.slots[0].tracks.empty()) {
        pl = std::make_shared<PlaylistSource>(s.slots[0]);
        pl->pull(nullptr, 0);   // opens the first track now, so the beacon starts with its name
        applySlot(req, s, pl->status());
        std::lock_guard<std::mutex> l(mu_);
        pl_ = pl;
    } else {
        dect2::AudioIn::Kind k = dect2::AudioIn::Tone;
        if (req.audioSrc == 0) k = dect2::AudioIn::Mic;
        else if (req.audioSrc == 1) k = dect2::AudioIn::File;
        else if (req.audioSrc == 3) k = dect2::AudioIn::Silence;
        const std::string arg = k == dect2::AudioIn::Mic ? req.audioDevice : req.file;
        if (k == dect2::AudioIn::File && arg.empty()) return fail("no audio file was chosen");
        if (!in.start(k, 48000, arg, req.toneHz, err)) return fail("the audio source did not start: " + err);
    }
    if (pl) req.pullAudio = [pl](float* st, int n) { return pl->pull(st, n); };
    else req.pullAudio = [&in](float* st, int n) { return in.read(st, n); };
    auto gen = dect2::makeKaalTxGenerator(req, rate, err);
    if (!gen) return fail(err);
    dect2::TxNetConfig nc = s.link.net();
    nc.cancel = &stopReq_;
    auto sink = dect2::makeNetTxSink(nc);
    dect2::TxTune tune;
    tune.sampleRate = rate;
    if (!sink->open(tune, err)) return fail(err);
    setStatus("sending to " + s.link.host + ":" + std::to_string(s.link.port) + " at " + std::to_string((long)rate) + " Hz");
    std::vector<dect2::cf32> buf(4096);
    uint64_t seenChange = pl ? pl->changeCount() : 0;
    while (!stopReq_) {
        if (pl && pl->changeCount() != seenChange) {   // a new track: the beacon text follows it (the audio carries on without a break)
            seenChange = pl->changeCount();
            dect2::TxRequest r2 = req;
            applySlot(r2, s, pl->status());
            std::string e2;
            if (auto g2 = dect2::makeKaalTxGenerator(r2, rate, e2)) gen = std::move(g2);
        }
        gen->generate(buf.data(), buf.size());
        float pk = 0;
        for (auto& x : buf) {
            x *= s.tx.level;
            x = dect2::cf32(std::max(-1.f, std::min(1.f, x.real())), std::max(-1.f, std::min(1.f, x.imag())));   // saturate, never wrap
            pk = std::max(pk, std::max(std::fabs(x.real()), std::fabs(x.imag())));
        }
        peak_ = pk;
        if (!sink->write(buf.data(), buf.size(), err)) { sink->close(); if (stopReq_) break; return fail(err); }
        samples_ = samples_.load() + (double)buf.size();
        if (gen->finished()) break;
    }
    sink->close();
    { std::lock_guard<std::mutex> l(mu_); pl_.reset(); }
    peak_ = 0;
    setStatus("stopped");
    running_ = false;
}

}  // namespace kaalapp
