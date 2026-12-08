// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "dect2/skywave/skywave_tx.h"
#include "dect2/skywave/skywave_client.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/mcp/mcp.h"
#include "dect2/tx/tx_params.h"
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

// The numbers of a request that shape the signal: one list for writing and for reading them
template <class R, class F> void numbers(R& r, F f) {
    auto& s = r.synth;
    auto& t = s.tx;
#define N(x) f(#x, x)
    N(r.kind); N(r.variant); N(r.baudIdx); N(r.shiftIdx); N(r.wpm); N(r.dbm); N(r.function); N(r.address); N(r.toneHz); N(r.lat); N(r.lon);
    N(r.reverse); N(r.deviationHz); N(r.preemphUs); N(r.rdsPi); N(r.slot); N(r.colorCode); N(r.talkgroup); N(r.analogVoice);
    N(s.dvbtMode); N(s.dvbtGuard); N(s.dvbtMod); N(s.dvbtRate); N(s.dvbtHier); N(s.dvbtRateLp); N(s.dvbtCellOn); N(s.dvbtCellId);
    N(s.dvbtInDepth); N(s.dvbtDvbh); N(s.dvbtTimeSlicing); N(s.dvbtMpeFec);
    N(s.isdbtBwMhz); N(s.isdbtMode); N(s.isdbtGuard); N(s.isdbtMod); N(s.isdbtRate);
    N(t.s1); N(t.s2field1); N(t.ext); N(t.giIdx); N(t.pp); N(t.tr); N(t.dataSymbols); N(t.l1Mod); N(t.l1Scrambled); N(t.t2Version);
    N(t.plpShort); N(t.plpMod); N(t.plpCod); N(t.plpRot); N(t.plpTi); N(t.cellId); N(t.networkId); N(t.systemId); N(t.plpId);
#undef N
    for (int i = 0; i < 12; i++) f("opt" + std::to_string(i), s.modeOpt[i]);
    for (int i = 0; i < 4; i++) f("val" + std::to_string(i), s.modeVal[i]);
}

std::string cut(std::string s, size_t n) {
    if (s.size() <= n) return s;
    while (n > 0 && ((unsigned char)s[n] & 0xC0) == 0x80) n--;   // not inside a UTF-8 character
    s.resize(n);
    return s;
}

}  // namespace

std::string paramsJson(const TxRequest& r) {
    std::string j = "{";
    const auto add = [&](const std::string& k, const std::string& v) { j += (j.size() > 1 ? "," : "") + quoted(k) + ":" + v; };
    const auto text = [&](const std::string& k, const std::string& v) { if (!v.empty()) add(k, quoted(v)); };
    const auto num = [&](const std::string& k, double v) { char b[32]; snprintf(b, sizeof b, "%.10g", std::isfinite(v) ? v : 0.0); add(k, b); };
    text("callsign", r.callsign); text("grid", r.grid); text("text", r.text); text("dest", r.dest); text("path", r.path);
    text("name", r.name); text("provider", r.provider); text("network", r.network);
    for (size_t i = 0; i < r.services.size() && i < 4; i++) add("service" + std::to_string(i), quoted(r.services[i]));
    num("bandwidthMhz", r.bandwidthMhz); num("serviceId", r.serviceId);
    numbers(r, [&](const std::string& k, const auto& v) { num(k, (double)v); });
    for (const auto& [k, v] : r.opt) num(k, v);
    return j + "}";
}

TxRequest wideRequest(const std::string& modeId, const std::string& from, const std::string& params) {
    TxRequest r;
    r.modeId = modeId;
    r.callsign = cut(from, 16);
    mcp::Json j;
    std::string e;
    const TxModeSpec* m = txModeById(modeId);
    if (!m || params.size() > 16384 || !mcp::parseJson(params, j, e) || !j.isObj()) return r;
    const std::pair<const char*, std::string TxRequest::*> fields[] = {{"callsign", &TxRequest::callsign}, {"grid", &TxRequest::grid},
        {"text", &TxRequest::text}, {"dest", &TxRequest::dest}, {"path", &TxRequest::path}, {"name", &TxRequest::name},
        {"provider", &TxRequest::provider}, {"network", &TxRequest::network}};
    for (const auto& f : fields) r.*f.second = cut(j.strOr(f.first, r.*f.second), 255);
    for (int i = 0; i < 4; i++)
        if (const mcp::Json* s = j.get("service" + std::to_string(i)); s && s->isStr()) r.services.push_back(cut(s->str, 64));
    const auto read = [&](const std::string& k, double lo, double hi, double def) {
        const double v = j.numOr(k, def);
        return std::isfinite(v) ? std::clamp(v, lo, hi) : def;
    };
    r.bandwidthMhz = read("bandwidthMhz", 1, 10, r.bandwidthMhz);
    r.serviceId = (int)read("serviceId", 0, 65535, r.serviceId);

    // The range of every number: what the rows of the mode's panel can write, and the default
    TxParamCtx ctx;
    ctx.analogVoice = j.numOr("r.analogVoice", 0) > 0.5;
    ctx.variant = (int)read("r.variant", 0, 255, 0);
    std::map<std::string, std::pair<double, double>> range, opt;
    const auto widen = [](auto& map, const std::string& k, double v) {
        auto [it, fresh] = map.try_emplace(k, v, v);
        if (!fresh) it->second = {std::min(it->second.first, v), std::max(it->second.second, v)};
    };
    const auto note = [&](const TxRequest& q) {
        numbers(q, [&](const std::string& k, const auto& v) { widen(range, k, (double)v); });
        for (const auto& [k, v] : q.opt) widen(opt, k, v);
    };
    note(TxRequest{});
    for (const TxParamDef& d : txParams(*m, ctx)) {
        if (d.type == TxPType::Text || d.type == TxPType::File) continue;
        std::vector<double> in = {d.lo, d.hi};
        if (d.type == TxPType::Bool) in = {0, 1};
        if (d.type == TxPType::Choice) { in.clear(); for (size_t i = 0; i < d.choices.size(); i++) in.push_back((double)i); }
        for (double v : in) {
            TxRequest q;
            txParamApply(d, v, {}, q);
            if (d.custom) widen(opt, d.key, txParamValue(d, v));   // the mode's own widget writes it
            note(q);
        }
    }
    if (modeId == "dvbt2") widen(range, "t.s1", 4);   // two rows make it together (profile, then SISO / MISO)
    if (ctx.analogVoice) widen(range, "r.analogVoice", 1);
    widen(range, "r.variant", ctx.variant && modeId == "qo100" ? 1 : 0);
    numbers(r, [&](const std::string& k, auto& v) {
        const auto& a = range.at(k);
        v = static_cast<std::remove_reference_t<decltype(v)>>(read(k, a.first, a.second, (double)v));
    });
    if (r.synth.tx.s1 == 2) r.synth.tx.s1 = 0;   // not a T2 preamble
    for (const auto& [k, a] : opt)
        if (const mcp::Json* v = j.get(k); v && v->isNum()) r.opt[k] = read(k, a.first, a.second, a.first);
    return r;
}

double satTvSymbolRate(const std::vector<WideSignal>& wide, double downHz) {
    for (const WideSignal& w : wide) {
        if (w.modeId != "dvbs" || std::fabs(w.freqHz - downHz) > 500e3) continue;
        const double rs = wideRequest(w.modeId, w.from, w.params).synth.modeVal[0];
        if (rs > 0) return rs;
    }
    return kSatTvSymbolRate;
}

namespace {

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
