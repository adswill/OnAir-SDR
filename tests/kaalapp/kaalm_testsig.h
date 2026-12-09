// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the KAAL-M receive chain: a row of the rate list made at the profile rate (Generator) or through the real transmit path (KaalmTxController at a link
// rate), then taken to the 250 kHz tuner rate with a clock error, a carrier offset, noise and an 8-bit quantiser (shared by test_kaalapp_rowsweep and kaalm_fake_rtl).
#pragma once
#include "dect2/dsp/resampler.h"
#include "dect2/kaalm/generator.h"
#include "kaalm_tx.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace kaalsig {
using namespace dect2;
using namespace dect2::kaalm;
inline constexpr double kRtl = 250000;

class SineSrc : public kaalapp::IAudioSource {
public:
    SineSrc(double hz, int ch) : hz_(hz), ch_(ch) {}
    size_t read(float* x, size_t frames) override {
        for (size_t i = 0; i < frames; i++, n_++)
            for (int c = 0; c < ch_; c++) x[i * ch_ + c] = (float)(0.3 * std::sin(2 * M_PI * hz_ * (double)n_ / 48000) + 0.1 * std::sin(2 * M_PI * 3.1 * hz_ * (double)n_ / 48000));
        return frames;
    }
    int sampleRate() const override { return 48000; }
    int channels() const override { return ch_; }
private:
    double hz_; int ch_; uint64_t n_ = 0;
};
struct Capture { double rate = 0; std::vector<cf32> iq; };
class CaptureSink : public TxSink {
public:
    explicit CaptureSink(std::shared_ptr<Capture> c) : c_(std::move(c)) {}
    bool open(const TxTune& t, std::string&) override { c_->rate = t.sampleRate; return true; }
    bool write(const cf32* x, size_t n, std::string&) override { c_->iq.insert(c_->iq.end(), x, x + n); return true; }
    void close() override {}
    double sampleRate() const override { return c_->rate; }
    bool realtime() const override { return false; }
private:
    std::shared_ptr<Capture> c_;
};

inline std::string slotName(int i) { return std::string("Sta") + (char)('A' + i); }

// The clean signal at the tuner rate (before the clock error), power-normalised by the caller. rateOut is the rate of the returned samples.
inline std::vector<cf32> cleanSignal(ProfileId id, int superframes, int link, double& rateOut, std::string& err) {
    const BroadcastProfile& p = profileById(id);
    if (link > 0) {
        auto cs = std::make_shared<Capture>();
        kaalapp::KaalmTxConfig c;
        c.profile = id;
        for (int i = 0; i < p.slots && i < 8; i++) {
            c.slot[i].source = std::make_shared<SineSrc>(440.0 * (1 + i), p.stereo ? 2 : 1);
            c.slot[i].name = slotName(i); c.slot[i].callsign = std::string("CALL") + (char)('A' + i);
        }
        c.meta.stationName = slotName(0); c.meta.callsign = "CALLA"; c.meta.nowPlaying = "Test tone";
        c.segmentSuperframes = 4;
        c.seconds = 2.4 * 4 * ((superframes + 3) / 4);
        c.sampleRateHz = link;
        c.sinkFactory = [cs] { return std::unique_ptr<TxSink>(new CaptureSink(cs)); };
        kaalapp::KaalmTxController ctl;
        if (!ctl.start(c, err)) return {};
        for (int i = 0; i < 60000 && ctl.running(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (cs->iq.empty()) { err = "transmit gave nothing: " + ctl.lastError(); return {}; }
        rateOut = cs->rate;
        return cs->iq;
    }
    Generator g;
    g.setProfile(id);
    const double sec = superframes * 2.4;
    for (int s = 0; s < p.slots; s++) {
        SlotInput in;
        in.channels = p.stereo ? 2 : 1;
        in.pcm.resize((size_t)(sec * 48000) * (size_t)in.channels);
        SineSrc src(440.0 * (1 + s), in.channels);
        src.read(in.pcm.data(), in.pcm.size() / (size_t)in.channels);
        in.name = slotName(s); in.callsign = std::string("CALL") + (char)('A' + s);
        g.setSlot(s, in);
    }
    StationMetadata md; md.stationName = slotName(0); md.callsign = "CALLA"; md.nowPlaying = "Test tone";
    g.setMetadata(md);
    rateOut = p.sampleRate;
    return g.renderBaseband();
}

// to the 250 kHz tuner rate + impairments: input SNR in the signal's own width
inline std::vector<cf32> toTuner(const std::vector<cf32>& bb, double rateIn, const BroadcastProfile& p, double snrDb, double cfoHz, double ppm, bool normTotal) {
    RationalResampler rs;
    rs.configure(rateIn, kRtl * (1.0 + ppm * 1e-6));
    std::vector<cf32> iq;
    rs.process(bb.data(), bb.size(), iq);
    double pw = 0;
    for (auto& v : iq) pw += std::norm(v);
    pw /= (double)iq.size();
    const double nPow = pw / std::pow(10.0, snrDb / 10.0) * (kRtl / p.widthHz());
    const double sigma = std::sqrt(nPow / 2);
    std::mt19937 rng(11);
    std::normal_distribution<double> nd(0, 1);
    const double gain = 0.25 / std::sqrt(normTotal ? pw + nPow : pw);   // the tuner's gain control keeps the whole input (mostly noise for a narrow signal) at a quarter of the range
    double ph = 0;
    std::vector<cf32> q(iq.size());
    auto quant = [&](double v) { const double x = std::max(-1.0, std::min(1.0, v)); return (float)((std::lround(127.5 + 127.5 * x) - 127.5) / 127.5); };
    for (size_t i = 0; i < iq.size(); i++) {
        const cf32 s = iq[i] * cf32((float)std::cos(ph), (float)std::sin(ph));
        ph += 2 * M_PI * cfoHz / kRtl;
        q[i] = cf32(quant(gain * (s.real() + sigma * nd(rng))), quant(gain * (s.imag() + sigma * nd(rng))));
    }
    return q;
}}  // namespace kaalsig
