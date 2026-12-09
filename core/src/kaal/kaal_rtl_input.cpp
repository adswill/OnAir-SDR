// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The rtl_tcp input of the onair-kaal app (kaal_rtl_input.h). The connection, the reconnects, the tuning commands and the 8-bit conversion are
// OnAir's rtl_tcp source (source_rtltcp.cpp), reached through makeSource(); this file only reads its ring, feeds the decoder and keeps a spectrum.
#include "dect2/kaal/kaal_rtl_input.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <mutex>
#include <thread>

namespace dect2 {

namespace {
constexpr int kFft = 1024;
}

struct KaalRtlInput::Impl {
    std::unique_ptr<KaalDecoder> dec = makeKaalVoiceDecoder();
    std::unique_ptr<IqSource> src;
    std::unique_ptr<IqRing> ring;
    std::thread th;
    std::atomic<bool> run{false};
    mutable std::mutex mu;
    KaalRtlConfig cfg;
    TuneSettings ts;
    std::string note;
    std::atomic<uint64_t> samples{0};
    KaalDecoderStatus last;
    std::vector<float> spec, acc;
    uint64_t specSeq = 0;
    int accN = 0;

    // The tuning commands go over the socket to the server: they are sent by this worker, never by the window thread that asked for them, so a server or a
    // link that stalls cannot freeze the window. The newest settings win; a failure shows in the status line.
    std::thread cmdTh;
    std::mutex cmu;
    std::condition_variable ccv;
    bool cmdPending = false, cmdStop = false;
    std::string retuneErr;
    bool retune(std::string&) {
        { std::lock_guard<std::mutex> lk(cmu); cmdPending = true; }
        ccv.notify_one();
        return true;
    }
    void commandLoop() {
        for (;;) {
            {
                std::unique_lock<std::mutex> lk(cmu);
                ccv.wait(lk, [&] { return cmdPending || cmdStop; });
                if (cmdStop) return;
                cmdPending = false;
            }
            TuneSettings t;
            { std::lock_guard<std::mutex> lk(mu); t = ts; }
            std::string e;
            const bool ok = src && src->retune(t, e);
            std::lock_guard<std::mutex> lk(mu);
            retuneErr = ok ? std::string() : e;
        }
    }

    void loop() {
        std::vector<cf32> buf(16384);
        Fft fft(kFft);
        std::vector<float> win(kFft);
        for (int i = 0; i < kFft; i++) win[i] = 0.5f - 0.5f * std::cos(2.0f * 3.14159265f * (float)i / (float)kFft);
        std::vector<cf32> blk;
        acc.assign(kFft, 0.f);
        while (run) {
            ring->waitData(4096, std::chrono::milliseconds(50));
            const size_t n = ring->read(buf.data(), buf.size());
            if (!n) continue;
            dec->feed(buf.data(), n);
            samples += n;
            for (size_t i = 0; i < n; i++) {
                blk.push_back(buf[i]);
                if ((int)blk.size() < kFft) continue;
                std::vector<cf32> x(blk.begin(), blk.end());
                for (int k = 0; k < kFft; k++) x[k] *= win[k];
                fft.forward(x.data());
                for (int k = 0; k < kFft; k++) acc[(k + kFft / 2) % kFft] += std::norm(x[k]);
                blk.clear();
                if (++accN >= 8) {
                    std::lock_guard<std::mutex> lk(mu);
                    spec.resize(kFft);
                    for (int k = 0; k < kFft; k++) spec[k] = 10.f * std::log10(acc[k] / accN / (float)(kFft * kFft) + 1e-12f);
                    specSeq++;
                    std::fill(acc.begin(), acc.end(), 0.f);
                    accN = 0;
                }
            }
            KaalDecoderStatus s;
            if (dec->status(s)) { std::lock_guard<std::mutex> lk(mu); last = s; }
        }
    }
};

KaalRtlInput::KaalRtlInput() : p_(new Impl) {}
KaalRtlInput::~KaalRtlInput() { disconnect(); }

void KaalRtlInput::setDecoder(std::unique_ptr<KaalDecoder> d) { if (!connected() && d) p_->dec = std::move(d); }
KaalDecoder& KaalRtlInput::decoder() { return *p_->dec; }
bool KaalRtlInput::connected() const { return p_->run; }
KaalRtlConfig KaalRtlInput::config() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->cfg; }

bool KaalRtlInput::connect(const KaalRtlConfig& c, std::string& err) {
    disconnect();
    Impl& m = *p_;
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = "rtltcp";
    d.nativeArgs = (c.host.find(':') != std::string::npos ? "[" + c.host + "]" : c.host) + ":" + std::to_string(c.port);
    d.serial = d.nativeArgs;
    d.name = "rtl_tcp " + d.nativeArgs + " (network)";
    m.src = makeSource(d);
    if (!m.src) { err = "no rtl_tcp support in this build"; return false; }
    m.ring = std::make_unique<IqRing>(1u << 22);
    m.ts = TuneSettings{};
    m.ts.centerHz = tunedHz(c);
    m.ts.radio["ds"] = c.directSampling == 1 ? "i" : c.directSampling == 2 ? "q" : "auto";   // sent before the frequency (source_rtltcp.cpp)
    m.ts.sampleRate = c.sampleRate;
    m.ts.rateChosen = true;
    m.ts.gainDb = c.gainDb;
    m.ts.radio["ppm"] = std::to_string(c.ppm);
    if (!m.src->start(m.ts, *m.ring, err)) { m.src.reset(); m.ring.reset(); return false; }
    {
        std::lock_guard<std::mutex> lk(m.mu);
        m.cfg = c;
        m.note = err;
        m.last = KaalDecoderStatus{};
        m.spec.clear();
        m.specSeq = 0;
        m.accN = 0;
    }
    m.samples = 0;
    m.dec->reset();
    m.dec->configure(m.src->sampleRate() > 0 ? m.src->sampleRate() : c.sampleRate);
    m.run = true;
    { std::lock_guard<std::mutex> lk(m.cmu); m.cmdStop = false; m.cmdPending = false; }
    { std::lock_guard<std::mutex> lk(m.mu); m.retuneErr.clear(); }
    m.cmdTh = std::thread([&m] { m.commandLoop(); });
    m.th = std::thread([&m] { m.loop(); });
    return true;
}

void KaalRtlInput::disconnect() {
    Impl& m = *p_;
    m.run = false;
    if (m.th.joinable()) m.th.join();
    { std::lock_guard<std::mutex> lk(m.cmu); m.cmdStop = true; }
    m.ccv.notify_all();
    if (m.cmdTh.joinable()) m.cmdTh.join();
    if (m.src) m.src->stop();
    m.src.reset();
    m.ring.reset();
}

bool KaalRtlInput::setFrequency(double hz, std::string& err) {
    if (!p_->run) { err = "not connected"; return false; }
    double was;
    { std::lock_guard<std::mutex> lk(p_->mu); was = p_->cfg.freqHz; p_->cfg.freqHz = hz; p_->ts.centerHz = tunedHz(p_->cfg); }
    const bool ok = p_->retune(err);
    if (ok && hz != was) p_->dec->retuned(hz - was);   // the decoder drops or shifts its lock now instead of discovering the move after bad frames
    return ok;
}
bool KaalRtlInput::setGain(double db, std::string& err) {
    if (!p_->run) { err = "not connected"; return false; }
    { std::lock_guard<std::mutex> lk(p_->mu); p_->cfg.gainDb = db; p_->ts.gainDb = db; }
    return p_->retune(err);
}
bool KaalRtlInput::setPpm(double ppm, std::string& err) {
    if (!p_->run) { err = "not connected"; return false; }
    { std::lock_guard<std::mutex> lk(p_->mu); p_->cfg.ppm = ppm; p_->ts.radio["ppm"] = std::to_string(ppm); }
    return p_->retune(err);
}
bool KaalRtlInput::setDirectSampling(int mode, std::string& err) {
    if (!p_->run) { err = "not connected"; return false; }
    mode = mode == 1 ? 1 : mode == 2 ? 2 : 0;
    {
        std::lock_guard<std::mutex> lk(p_->mu);
        p_->cfg.directSampling = mode;
        p_->ts.radio["ds"] = mode == 1 ? "i" : mode == 2 ? "q" : "auto";
        p_->ts.centerHz = tunedHz(p_->cfg);
    }
    return p_->retune(err);
}
bool KaalRtlInput::setUpconverter(double hz, std::string& err) {
    if (!p_->run) { err = "not connected"; return false; }
    { std::lock_guard<std::mutex> lk(p_->mu); p_->cfg.upconverterHz = hz; p_->ts.centerHz = tunedHz(p_->cfg); }
    return p_->retune(err);
}
KaalRtlStatus KaalRtlInput::status() {
    Impl& m = *p_;
    KaalRtlStatus s;
    s.state = m.run ? KaalRtlStatus::Streaming : KaalRtlStatus::Stopped;
    s.samples = m.samples;
    if (m.run && m.src) {
        s.rateHz = m.src->sampleRate();
        s.message = m.src->statusNote();
        s.dropped = m.ring ? m.ring->dropped() : 0;
    }
    std::lock_guard<std::mutex> lk(m.mu);
    s.rx = m.last;
    if (!m.retuneErr.empty()) s.message = m.retuneErr;
    if (s.message.empty()) s.message = m.note;
    return s;
}

bool KaalRtlInput::spectrum(std::vector<float>& db, uint64_t& seq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->spec.empty() || p_->specSeq == seq) return false;
    db = p_->spec;
    seq = p_->specSeq;
    return true;
}

} // namespace dect2
