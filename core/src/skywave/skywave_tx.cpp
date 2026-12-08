// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "dect2/skywave/skywave_tx.h"
#include "dect2/skywave/skywave_client.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/engine/mode_tuning.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

namespace dect2::skywave {
namespace {

std::string quoted(const std::string& s) {
    std::string o = "\"";
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
        else if (c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o += b; }
        else o += (char)c;
    }
    return o + "\"";
}

// the settings a receiving OnAir needs to make the same signal again (no file paths: they mean nothing elsewhere)
std::string paramsJson(const TxRequest& r) {
    std::string j = "{";
    const auto add = [&](const std::string& k, const std::string& v) { j += (j.size() > 1 ? "," : "") + quoted(k) + ":" + v; };
    const auto text = [&](const char* k, const std::string& v) { if (!v.empty()) add(k, quoted(v)); };
    const auto num = [&](const std::string& k, double v) { char b[32]; snprintf(b, sizeof b, "%.10g", std::isfinite(v) ? v : 0.0); add(k, b); };
    text("callsign", r.callsign); text("grid", r.grid); text("text", r.text); text("dest", r.dest); text("path", r.path);
    text("name", r.name); text("provider", r.provider); text("network", r.network);
    for (size_t i = 0; i < r.services.size(); i++) add("service" + std::to_string(i), quoted(r.services[i]));
    num("bandwidthMhz", r.bandwidthMhz); num("kind", r.kind); num("variant", r.variant); num("serviceId", r.serviceId);
    for (const auto& [k, v] : r.opt) num(k, v);
    return j + "}";
}

double signalBandwidthHz(const TxModeSpec& m, const TxRequest& r) {
    if (m.stdMode == 0) return (r.bandwidthMhz > 0 ? r.bandwidthMhz : 8) * 1e6;
    if (m.stdMode == 6) return (r.synth.isdbtBwMhz >= 7 ? r.synth.isdbtBwMhz : 6) * 1e6;
    if (m.stdMode == 7) return 200e3;   // FM broadcast
    const ModeTuning* mt = modeTuning(m.stdMode);
    return mt && mt->bandwidthMhz > 0 ? mt->bandwidthMhz * 1e6 : m.minRateHz;
}

class SkywaveTxSink : public TxSink {
public:
    SkywaveTxSink(const TxRequest& r, double powerW) : req_(r), powerW_(powerW) {}
    ~SkywaveTxSink() override { close(); }

    bool open(const TxTune& t, std::string& err) override {
        const TxModeSpec* m = txModeById(req_.modeId);
        if (!m) { err = "this mode cannot be transmitted by OnAir SDR"; return false; }
        const Snapshot s = Client::instance().snapshot();
        if (s.link != LinkState::Online) { err = "Skywave is not connected" + (s.reason.empty() ? std::string() : ": " + s.reason); return false; }
        if (!s.canTransmit) { err = s.reason.empty() ? std::string("Listen only") : "Listen only: " + s.reason; return false; }
        rate_ = t.sampleRate > 0 ? t.sampleRate : 48000;
        // the generator puts the signal this far below the radio's centre; here it is moved back to the middle, so only its own width is sent
        shiftHz_ = txModeTuneOffsetHz(*m);
        bandwidthHz_ = signalBandwidthHz(*m, req_);
        wide_ = bandwidthHz_ * 1.1 > kMaxIqRate;
        skyRate_ = kMaxIqRate;
        for (double c : {12000.0, 48000.0, 192000.0})
            if (c >= bandwidthHz_ * 1.25) { skyRate_ = c; break; }
        if (!wide_) {
            // the resampler raises a rate at most 4 times: take the generator's own rate when it is much below the chosen one
            if (skyRate_ > rate_ * 4) skyRate_ = rate_;
            if (!resampler_.configure(rate_, skyRate_)) { err = "Skywave cannot convert this sample rate"; return false; }
        }
        phase_ = 0;
        next_ = std::chrono::steady_clock::now();
        if (!send(t, err)) return false;
        open_ = true;
        return true;
    }
    bool write(const cf32* x, size_t n, std::string& err) override {
        if (Client::instance().txCut(err)) { open_ = false; return false; }
        if (!Client::instance().running()) { err = "Skywave stopped"; return false; }
        if (!wide_ && std::any_of(x, x + n, [](cf32 v) { return std::norm(v) > 1e-12f; })) quiet_ = 0;
        else quiet_ += n;
        if (!wide_) {
            mixed_.resize(n);
            const double step = 2 * 3.14159265358979323846 * shiftHz_ / rate_;
            for (size_t i = 0; i < n; i++) {
                mixed_[i] = x[i] * cf32((float)std::cos(phase_), (float)std::sin(phase_));
                phase_ = std::remainder(phase_ + step, 2 * 3.14159265358979323846);
            }
            out_.clear();
            resampler_.process(mixed_.data(), n, out_);
            // pure silence is not sent (the first 20 ms of it still are: the filter's tail)
            if (!out_.empty() && quiet_ <= (size_t)(rate_ * 0.02)) Client::instance().txIq(out_.data(), out_.size());
        }
        const auto now = std::chrono::steady_clock::now();
        if (next_ < now - std::chrono::milliseconds(200)) next_ = now;
        next_ += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>((double)n / rate_));
        std::this_thread::sleep_until(next_);
        return true;
    }
    bool retune(const TxTune& t, std::string& err) override {
        Client::instance().txStop();
        return send(t, err);
    }
    void close() override {
        if (open_) Client::instance().txStop();
        open_ = false;
    }
    double sampleRate() const override { return rate_; }
    bool basebandOnly() const override { return true; }
    std::string name() const override { return "Skywave"; }

private:
    bool send(const TxTune& t, std::string& err) {
        TxStart s;
        s.freqHz = txRadioHz(t) - shiftHz_;
        const Limits lim = limitsFor(s.freqHz);
        if (bandwidthHz_ > lim.maxBandwidthHz) {
            char b[160];
            snprintf(b, sizeof b, "this signal is %.4g kHz wide; Skywave allows at most %.4g kHz on this frequency", bandwidthHz_ / 1e3, lim.maxBandwidthHz / 1e3);
            err = b;
            return false;
        }
        s.bandwidthHz = bandwidthHz_;
        s.sampleRate = wide_ ? kMaxIqRate : skyRate_;
        s.powerW = std::clamp(powerW_, 0.0, lim.maxPowerW);
        s.modeId = req_.modeId;
        s.wide = wide_;
        if (wide_) s.params = paramsJson(req_);
        // the weak-signal modes send a message built from several fields, not the text field alone
        s.text = req_.modeId == "ft8" || req_.modeId == "ft4" || req_.modeId == "wspr" ? txFtxMessage(req_) : req_.text;
        Client::instance().txStart(s);
        return true;
    }
    TxRequest req_;
    double powerW_, rate_ = 48000, skyRate_ = 48000, shiftHz_ = 0, bandwidthHz_ = 0, phase_ = 0;
    bool wide_ = false, open_ = false;
    size_t quiet_ = 0;
    ExactResampler resampler_;
    std::vector<cf32> mixed_, out_;
    std::chrono::steady_clock::time_point next_;
};

}  // namespace

std::unique_ptr<TxSink> makeSkywaveTxSink(const TxRequest& r, double powerW) { return std::make_unique<SkywaveTxSink>(r, powerW); }

}  // namespace dect2::skywave
