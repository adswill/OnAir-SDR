// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "dect2/skywave/skywave_source.h"
#include "dect2/net/map_guard.h"
#include "../source/native_common.h"
#include "dect2/dsp/resampler.h"
#include "dect2/mcp/mcp.h"
#include "dect2/tx/tx.h"
#include <algorithm>
#include <cmath>
#include <map>

namespace dect2::skywave {
namespace {

std::mutex gSetupMu;
Setup gSetup;

// Wide transmissions are regenerated here from the mode and its settings; these bound the rate and the CPU used.
constexpr double kMaxRateHz = 10.24e6;
constexpr int kMaxWideAtOnce = 2;

double wideBandwidth(const WideSignal& w, const TxModeSpec& m) {
    return w.bandwidthHz > 0 ? w.bandwidthHz : std::max(m.minRateHz, m.nominalRateHz) * 0.8;
}

// params comes from another user: only content fields are taken, never a file or a device.
TxRequest wideRequest(const WideSignal& w) {
    TxRequest r;
    r.modeId = w.modeId;
    r.callsign = w.from;
    mcp::Json j;
    std::string e;
    if (!mcp::parseJson(w.params, j, e) || !j.isObj()) return r;
    const std::pair<const char*, std::string TxRequest::*> fields[] = {{"callsign", &TxRequest::callsign}, {"grid", &TxRequest::grid},
        {"text", &TxRequest::text}, {"dest", &TxRequest::dest}, {"path", &TxRequest::path}, {"name", &TxRequest::name},
        {"provider", &TxRequest::provider}, {"network", &TxRequest::network}};
    for (const auto& f : fields) r.*f.second = j.strOr(f.first, r.*f.second);
    r.bandwidthMhz = std::min(std::max(j.numOr("bandwidthMhz", r.bandwidthMhz), 1.0), 10.0);
    if (const mcp::Json* s = j.get("services"); s && s->isArr())
        for (const mcp::Json& o : s->arr)
            if (o.isStr() && r.services.size() < 4) r.services.push_back(o.str);
    return r;
}

struct WideVoice {
    std::unique_ptr<TxGenerator> gen;   // null: it could not be made
    double scale = 0;                   // 1 / RMS of the generator
    double phase = 0, fadePhase = 0;
};

class SkywaveSource : public native::NativeSource {
public:
    ~SkywaveSource() override { stop(); }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        Client& c = Client::instance();
        c.tune(s.centerHz, kSourceRateHz);   // before start: the engine hears it first thing
        if (!c.running() && !c.start(storedSetup(), err)) return false;
        if (!configure(s, err, false)) return false;
        if (!sim_) { mapguard::simBegin(); sim_ = true; }   // invented signals: nothing decoded from them leaves this computer
        return true;
    }
    bool configure(const TuneSettings& s, std::string&, bool) override {
        // The asked rate, raised when a wide transmission near the dial needs more
        double want = std::max(kSourceRateHz, std::min(s.sampleRate, kMaxRateHz));
        for (const WideSignal& w : Client::instance().wideSignals())
            if (const TxModeSpec* m = txModeById(w.modeId)) {
                const double need = std::max(m->minRateHz, 2 * std::fabs(w.freqHz - s.centerHz) + wideBandwidth(w, *m));
                if (need <= kMaxRateHz) want = std::max(want, need);
            }
        rate_ = want;
        requested_ = s.sampleRate;
        gain_ = (float)std::pow(10.0, std::min(std::max(s.gainDb, 0.0), 40.0) / 20.0);
        Client::instance().tune(s.centerHz, kSourceRateHz);
        return true;
    }
    void closeDevice() override {   // the engine stays: the Skywave tab shows its stations and chat
        if (sim_) { mapguard::simEnd(); sim_ = false; }
    }
    void streamLoop() override {
        Client& c = Client::instance();
        std::vector<cf32> iq, up;
        RationalResampler res;
        double outRate = rate_;
        if (!res.configure(kSourceRateHz, outRate)) { res.configure(kSourceRateHz, kSourceRateHz); rate_ = outRate = kSourceRateHz; }
        std::map<std::string, WideVoice> voices;
        double unitsPerMilli = 0;   // stream amplitude of a 0 dBm signal
        while (run_ && c.running()) {
            iq.clear();
            double centre = 0, rate = 0;
            if (!c.readIq(iq, centre, rate, 100) || iq.empty() || std::fabs(rate - kSourceRateHz) > 1) continue;
            const std::vector<WideSignal> wide = c.wideSignals();
            if (!wide.empty()) {   // the engine's level control is its own: take the stream's RMS as what the S-meter reads
                double p = 0;
                for (const cf32& v : iq) p += std::norm(v);
                const double u = std::sqrt(p / iq.size()) / std::pow(10.0, c.snapshot().smeterDbm / 20.0);
                unitsPerMilli = unitsPerMilli > 0 ? 0.95 * unitsPerMilli + 0.05 * u : u;
            }
            std::vector<cf32>* out = &iq;
            if (!res.passthrough()) { up.clear(); res.process(iq.data(), iq.size(), up); out = &up; }
            mix(wide, voices, centre, outRate, unitsPerMilli, *out);
            const float g = gain_.load();
            for (cf32& v : *out) v *= g;
            push(out->data(), out->size());
        }
    }

    void mix(const std::vector<WideSignal>& wide, std::map<std::string, WideVoice>& voices, double centre, double rate, double unitsPerMilli,
             std::vector<cf32>& out) {
        std::erase_if(voices, [&](const auto& v) {
            return std::none_of(wide.begin(), wide.end(), [&](const WideSignal& w) { return w.id + w.modeId + w.params == v.first; });
        });
        int used = 0;
        std::vector<cf32> x;
        for (const WideSignal& w : wide) {
            const TxModeSpec* m = txModeById(w.modeId);
            if (!m || used >= kMaxWideAtOnce || rate < m->minRateHz) continue;
            const double offset = w.freqHz - centre;
            if (std::fabs(offset) + wideBandwidth(w, *m) / 2 > rate / 2) continue;
            used++;
            auto [it, fresh] = voices.try_emplace(w.id + w.modeId + w.params);
            WideVoice& v = it->second;
            if (fresh) {
                std::string err;
                v.gen = makeTxGenerator(*m, wideRequest(w), rate, err);
                if (!v.gen) dect2::diagLog("Skywave: a %s transmission cannot be made here: %s", m->name, err.c_str());
                v.fadePhase = std::fmod(std::fabs(w.freqHz), 6.28);
            }
            if (!v.gen) continue;
            x.resize(out.size());
            v.gen->generate(x.data(), x.size());
            if (v.scale == 0) {
                const float rms = txMeasure(x.data(), x.size()).rms;
                if (rms > 1e-6f) v.scale = 1.0 / rms;
            }
            // light fading: about 2 dB, a few seconds per cycle
            v.fadePhase += 6.283185307 * 0.3 * out.size() / rate;
            const double a = std::min(0.5, unitsPerMilli * std::pow(10.0, w.signalDbm / 20.0)) * v.scale * (1.0 + 0.2 * std::sin(v.fadePhase));
            const double step = 6.283185307179586 * (offset + txModeTuneOffsetHz(*m)) / rate;
            const std::complex<double> rot(std::cos(step), std::sin(step));
            std::complex<double> osc(std::cos(v.phase), std::sin(v.phase));
            for (size_t i = 0; i < out.size(); i++) {
                out[i] += x[i] * cf32((float)(a * osc.real()), (float)(a * osc.imag()));
                osc *= rot;
            }
            v.phase = std::fmod(v.phase + step * out.size(), 6.283185307179586);
        }
    }

private:
    std::atomic<float> gain_{1.f};
    bool sim_ = false;
};

}  // namespace

void setStoredSetup(const Setup& s) { std::lock_guard<std::mutex> lk(gSetupMu); gSetup = s; }
Setup storedSetup() { std::lock_guard<std::mutex> lk(gSetupMu); return gSetup; }

DeviceInfo sourceDevice() {
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.name = "Skywave (simulated radio)";
    d.board = "skywave";
    d.serial = "skywave";
    d.minRateHz = kSourceRateHz;
    d.maxRateHz = kMaxRateHz;
    d.gainMinDb = 0;
    d.gainMaxDb = 40;
    return d;
}

std::unique_ptr<IqSource> makeSkywaveSource() { return std::make_unique<SkywaveSource>(); }

}  // namespace dect2::skywave
