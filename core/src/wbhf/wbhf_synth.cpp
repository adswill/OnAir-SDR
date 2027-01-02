// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

#include "dect2/wbhf/wbhf_synth.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/wbhf/wbhf_gen.h"
#include "dect2/wbhf/wbhf_rx.h"
#include <algorithm>
#include <cmath>
#include <span>

namespace dect2 {
using namespace wbhf;

const std::vector<WbhfDemo>& wbhfDemoMessages() {
    static const std::vector<WbhfDemo> list = [] {
        std::vector<WbhfDemo> l{{{24, 2, Intl::Short, 9}, ""}, {{3, 3, Intl::Short, 7}, ""}, {{12, 0, Intl::Short, 7}, ""}, {{48, 7, Intl::Short, 7}, ""}, {{6, 5, Intl::UltraShort, 7}, ""}};
        for (WbhfDemo& d : l) {
            d.text = "TEST " + std::to_string(d.mode.kHz) + " kHz WID " + std::to_string(d.mode.wid) + ", OnAir SDR demo signal. ";
            if (d.mode.wid) d.text += "The quick brown fox jumps over the lazy dog. This message was made by the program itself and was never on the air. 0123456789 END OF TEST";
        }
        return l;
    }();
    return list;
}

namespace {

class WbhfSynth : public ModeSynth {
public:
    WbhfSynth(const SynthConfig& cfg, double rate) : rate_(rate), at_(cfg.cfoHz - tuneOffsetAt(wbhfTuning(), rate)), noise_(19) {
        for (const WbhfDemo& d : wbhfDemoMessages()) if (std::fabs(at_) + Modulator::spanHz(d.mode.kHz) / 2 <= rate / 2) list_.push_back(&d);
        const double snr = std::clamp(cfg.snrDb < -100 ? 60.0 : cfg.snrDb, -30.0, 60.0);
        const double noise = std::pow(10, -snr / 10) * rate / 48000;   // the power beside a signal of 1
        gain_ = (float)std::min(0.2, 0.25 / std::sqrt(noise));
        sigma_ = (float)(gain_ * std::sqrt(noise / 2));
        pause_ = (size_t)(kPauseSec * rate);
    }
    bool empty() const { return list_.empty(); }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        for (size_t done = 0; done < n;) {
            const size_t left = n - done;
            if (pause_) {
                const size_t m = std::min(left, pause_);
                std::fill_n(out + done, m, cf32(0, 0));
                done += m; pause_ -= m;
                if (!pause_) start();
            } else if (waveAt_ < wave_.size()) {
                const size_t m = std::min(left, wave_.size() - waveAt_);
                for (size_t i = 0; i < m; i++) out[done + i] = wave_[waveAt_ + i] * gain_;
                done += m; waveAt_ += m;
            } else if (ended_) { ended_ = false; pause_ = (size_t)(kPauseSec * rate_); }
            else more();
        }
        noise_.add(out, n, sigma_);
    }

private:
    static constexpr double kPauseSec = 0.6;
    static constexpr size_t kSymbols = 64;   // made at a time

    void start() {
        const WbhfDemo& d = *list_[next_];
        next_ = (next_ + 1) % list_.size();
        GenConfig g;
        g.mode = d.mode;
        symbols_ = symbols(g, std::span((const uint8_t*)d.text.data(), d.text.size()));
        symbolAt_ = 0;
        mod_.configure(d.mode.kHz, rate_, at_);
    }
    void more() {
        wave_.clear(); waveAt_ = 0;
        const size_t m = std::min(kSymbols, symbols_.size() - symbolAt_);
        if (m) { mod_.process(&symbols_[symbolAt_], m, wave_); symbolAt_ += m; }
        else { mod_.flush(wave_); symbols_.clear(); symbolAt_ = 0; ended_ = true; }
    }

    double rate_, at_;
    std::vector<const WbhfDemo*> list_;
    size_t next_ = 0, pause_ = 0, symbolAt_ = 0, waveAt_ = 0;
    bool ended_ = false;
    std::vector<cf32> symbols_, wave_;
    Modulator mod_;
    float gain_ = 0, sigma_ = 0;
    genutil::NoiseSource noise_;
};

} // namespace

std::unique_ptr<ModeSynth> makeWbhfSynth(const SynthConfig& cfg, double sampleRate) {
    if (!(sampleRate >= wbhfTuning().minSampleRate - 1)) return nullptr;
    auto s = std::make_unique<WbhfSynth>(cfg, sampleRate);
    if (s->empty()) return nullptr;
    return s;
}

} // namespace dect2
