// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tx/tx_dpd_obs.h"
#include "dect2/common/mathconst.h"
#include "dect2/engine/device_claims.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace dect2::dpd {
namespace {

TuneSettings tuneFor(const ObsSetup& s, const TxTune& tx) {
    TuneSettings t;
    t.centerHz = s.centerHz > 0 ? s.centerHz : txRadioHz(tx) + s.offsetHz;
    t.sampleRate = s.rateHz;
    t.rateChosen = true;                       // a driver's own cap on the rate must not lower what the user chose
    t.bandwidthMhz = s.rateHz / 1e6 * 0.8;
    t.gainDb = s.gainDb; t.lnaDb = s.lnaDb; t.vgaDb = s.vgaDb; t.ampOn = s.ampOn; t.biasTee = s.biasTee;
    t.radio = s.radio;
    return t;
}

// A radio of its own, opened like any receiver of the app.
class RadioObserver : public Observer {
public:
    RadioObserver(const ObsSetup& s, const TxTune& tx) : s_(s), tx_(tx) {}
    ~RadioObserver() override { stop(); }
    bool start(IqRing& ring, std::string& err) override {
        int holder = 0;
        if (!claimDevice(s_.device, kDpdClaimOwner, &holder)) {
            err = "the observation radio is in use by " + deviceHolderText(holder) + ": choose a second radio for the observation";
            return false;
        }
        claimed_ = true;
        src_ = makeSource(s_.device);
        if (!src_) { err = "the observation radio could not be opened"; stop(); return false; }
        if (!src_->start(tuneFor(s_, tx_), ring, err)) { if (err.empty()) err = "the observation radio did not start"; src_.reset(); stop(); return false; }
        return true;
    }
    void stop() override {
        if (src_) { src_->stop(); src_.reset(); }
        if (claimed_) { releaseDevice(kDpdClaimOwner); claimed_ = false; }
    }
    double sampleRate() const override { return src_ ? src_->sampleRate() : 0; }
    std::string name() const override { return s_.device.name.empty() ? "observation radio" : s_.device.name; }
    uint64_t overflows() const override { return src_ ? src_->driverOverflows() : 0; }   // (what the ring dropped, the ring counts)
private:
    ObsSetup s_; TxTune tx_;
    std::unique_ptr<IqSource> src_;
    bool claimed_ = false;
};

// The RX side of the transmit radio, through the sink.
class SinkObserver : public Observer {
public:
    SinkObserver(const ObsSetup& s, const TxTune& tx, TxSink* sink) : s_(s), tx_(tx), sink_(sink) {}
    ~SinkObserver() override { stop(); }
    bool start(IqRing& ring, std::string& err) override {
        if (!sink_) { err = "no transmit radio"; return false; }
        if (!sink_->fullDuplex()) { err = "this radio cannot receive while it transmits: use a second radio for the observation"; return false; }
        const TuneSettings t = tuneFor(s_, tx_);
        if (!sink_->openObservation(tx_, s_.rateHz, s_.gainDb, t.centerHz - txRadioHz(tx_), ring, rate_, err)) {
            if (err.empty()) err = "the radio's receiver could not be opened";
            return false;
        }
        open_ = true;
        return true;
    }
    void stop() override { if (open_ && sink_) sink_->closeObservation(); open_ = false; }
    double sampleRate() const override { return rate_; }
    std::string name() const override { return "the transmit radio's own receiver"; }
    uint64_t overflows() const override { return sink_ && open_ ? sink_->observationOverflows() : 0; }
private:
    ObsSetup s_; TxTune tx_; TxSink* sink_;
    double rate_ = 0; bool open_ = false;
};

// A model of an amplifier (Rapp compression, AM/PM, a short memory) behind the predistorter, and of an observation receiver that is not synchronised with
// the transmitter (latency, a few samples of delay, a carrier offset, an unknown gain and phase, noise). Fed from the transmit thread; it needs no radio.
class SimObserver : public Observer {
public:
    explicit SimObserver(const ObsSetup& s, double txRate) : s_(s), rate_(txRate) {}
    bool start(IqRing& ring, std::string&) override {
        ring_ = &ring;
        fifo_.assign((size_t)std::max(8.0, s_.simLatencyMs * 1e-3 * rate_) + 37, std::complex<float>(0.f, 0.f));
        pos_ = 0; ph_ = 0; z_[0] = z_[1] = z_[2] = {};
        return true;
    }
    void stop() override { ring_ = nullptr; }
    double sampleRate() const override { return rate_; }
    std::string name() const override { return "simulated amplifier"; }
    bool wantsFeed() const override { return true; }
    void feed(const std::complex<float>* v, size_t n) override {
        if (!ring_) return;
        const double asat = std::max(0.1, s_.simSat), p = 2.0, pm = 0.6;
        const std::complex<float> h[3] = {{1.f, 0.f}, {0.10f, 0.05f}, {0.f, -0.03f}};
        const std::complex<float> g(0.08f * 0.8f, 0.08f * 0.6f);   // an attenuator and an unknown phase on the way to the receiver
        const double dph = 2.0 * 3.14159265358979323846 * s_.simCfoHz / rate_;
        const float nz = (float)(0.08 * std::pow(10.0, -s_.simSnrDb / 20.0) * 0.2);   // about the rms of the signal times the SNR
        out_.resize(n);
        for (size_t i = 0; i < n; i++) {
            const std::complex<float> u = v[i];
            const double r = math::mag(u);
            std::complex<float> a(0.f, 0.f);
            if (r > 0) {
                const double m = r / std::pow(1.0 + std::pow(r / asat, 2 * p), 1.0 / (2 * p));
                const double q = (r / asat) * (r / asat);
                a = std::polar((float)m, (float)(std::arg(u) + pm * q / (1.0 + q)));
            }
            z_[2] = z_[1]; z_[1] = z_[0]; z_[0] = a;
            const std::complex<float> pa = h[0] * z_[0] + h[1] * z_[1] + h[2] * z_[2];
            fifo_[pos_] = pa;                              // the sample comes out latency + 37 samples later
            pos_ = (pos_ + 1) % fifo_.size();
            const std::complex<float> d = fifo_[pos_];
            ph_ += dph; if (ph_ > 6.283185307179586) ph_ -= 6.283185307179586;
            rng_ = rng_ * 1664525u + 1013904223u;
            const float n1 = ((rng_ >> 8) & 0xFFFF) / 65536.f - 0.5f;
            rng_ = rng_ * 1664525u + 1013904223u;
            const float n2 = ((rng_ >> 8) & 0xFFFF) / 65536.f - 0.5f;
            out_[i] = g * d * std::polar(1.f, (float)ph_) + std::complex<float>(n1, n2) * nz * 3.46f;
        }
        ring_->write(out_.data(), n);
    }
private:
    ObsSetup s_;
    double rate_;
    IqRing* ring_ = nullptr;
    std::vector<std::complex<float>> fifo_, out_;
    size_t pos_ = 0;
    double ph_ = 0;
    std::complex<float> z_[3];
    uint32_t rng_ = 12345;
};

}

std::function<std::unique_ptr<Observer>(const TxTune&, double, TxSink*, std::string&)> makeObserverFactory(const ObsSetup& s) {
    return [s](const TxTune& tune, double txRate, TxSink* sink, std::string&) -> std::unique_ptr<Observer> {
        if (s.kind == ObsSetup::Simulated) return std::make_unique<SimObserver>(s, txRate);
        if (s.kind == ObsSetup::SameRadio) return std::make_unique<SinkObserver>(s, tune, sink);
        return std::make_unique<RadioObserver>(s, tune);
    };
}

}
