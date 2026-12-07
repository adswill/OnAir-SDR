// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "dect2/dtr/dtr_gen.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

struct DtrGenerator::Tx {
    DtrTx spec;
    double periodS = 0, dwellS = 0, startS = 0;   // in samples
    std::mt19937 rng;
    std::vector<int> order;       // the channel order of the current pass (n)
    int64_t hop = -1;             // the hop whose channel is chosen
    int ch = -1;                  // grid channel index of that hop
    double phase = 0;
    int64_t sym = -1;
    double level = 0;             // current symbol's frequency offset, Hz
    double sps = 0;
};

DtrGenerator::DtrGenerator(double rate, double centreHz, const std::vector<DtrTx>& txs, double snrDb, unsigned seed)
    : fs_(rate), centre_(centreHz), rng_(seed) {
    // a transmitter of unit amplitude has power 1; the noise in 50 kHz is sigma^2 * 50e3 / fs
    sigma_ = std::sqrt(std::pow(10.0, -snrDb / 10.0) * fs_ / kDtrStepHz);
    for (const DtrTx& s : txs) {
        Tx t; t.spec = s; t.rng.seed(s.seed);
        t.periodS = (s.dwellMs + s.guardMs) * 1e-3 * fs_;
        t.dwellS = s.dwellMs * 1e-3 * fs_;
        t.startS = s.startSec * fs_;
        t.sps = fs_ / kDtrGenSymbolRate;
        t.order.resize(kDtrPerHopset);
        for (int i = 0; i < kDtrPerHopset; i++) t.order[i] = i;
        tx_.push_back(std::move(t));
    }
}

DtrGenerator::~DtrGenerator() = default;

void DtrGenerator::generate(cf32* out, size_t n) {
    const double inv = 2.0 * M_PI / fs_;
    const double ramp = std::max(2.0, 30e-6 * fs_);
    for (size_t i = 0; i < n; i++, pos_++) {
        double re = sigma_ * nd_(rng_) * M_SQRT1_2, im = sigma_ * nd_(rng_) * M_SQRT1_2;
        for (Tx& t : tx_) {
            const double rel = (double)pos_ - t.startS;
            if (rel < 0) continue;
            const int64_t hop = (int64_t)std::floor(rel / t.periodS);
            const double within = rel - (double)hop * t.periodS;
            if (hop != t.hop) {
                t.hop = hop;
                const int slot = (int)(hop % kDtrPerHopset);
                if (slot == 0) std::shuffle(t.order.begin(), t.order.end(), t.rng);   // a new pass: a new pseudo-random order
                t.ch = dtrChannelOf(t.spec.hopset, t.order[slot]);
                t.phase = 0; t.sym = -1;
            }
            if (within >= t.dwellS) continue;
            const double fch = dtrChannelHz(t.ch) - centre_;
            if (std::fabs(fch) > 0.5 * fs_ - 30e3) continue;   // outside the capture
            const int64_t sym = (int64_t)(within / t.sps);
            if (sym != t.sym) { t.sym = sym; t.level = ((int)(t.rng() % 8) - 3.5) * kDtrGenLevelStepHz; }
            t.phase += inv * (fch + t.spec.cfoHz + t.level);
            double a = 1.0;
            if (within < ramp) a = within / ramp; else if (t.dwellS - within < ramp) a = (t.dwellS - within) / ramp;
            re += a * std::cos(t.phase); im += a * std::sin(t.phase);
        }
        out[i] = cf32((float)re, (float)im);
    }
}

std::vector<cf32> dtrScene(double rate, double centreHz, double seconds, const std::vector<DtrTx>& txs, double snrDb, unsigned seed) {
    DtrGenerator g(rate, centreHz, txs, snrDb, seed);
    std::vector<cf32> x((size_t)(rate * seconds));
    g.generate(x.data(), x.size());
    return x;
}

namespace {
class DtrSynth : public ModeSynth {
public:
    DtrSynth(const SynthConfig& c, double rate, const std::vector<DtrTx>& txs, double centre)
        : rate_(rate), g_(rate, centre, txs, c.snrDb, 7) {
        scale_ = (float)(0.2 / std::sqrt(g_.noiseSigma() * g_.noiseSigma() + 1.0));
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override { g_.generate(out, n); for (size_t i = 0; i < n; i++) out[i] *= scale_; }
private:
    double rate_; DtrGenerator g_; float scale_ = 1;
};
} // namespace

std::unique_ptr<ModeSynth> makeDtrSynth(const SynthConfig& cfg, double sampleRate) {
    std::vector<DtrTx> txs;
    const int hs = std::clamp(cfg.modeOpt[1] > 0 ? cfg.modeOpt[1] : 1, 1, kDtrHopsets);
    const double dwell = (cfg.modeOpt[2] > 0 ? cfg.modeOpt[2] : 100) * 0.1;
    auto add = [&](int h, unsigned seed) { DtrTx t; t.hopset = h; t.dwellMs = dwell; t.cfoHz = cfg.cfoHz; t.seed = seed; txs.push_back(t); };
    if (cfg.modeOpt[0] == 0) add(hs, 1);
    else if (cfg.modeOpt[0] == 1) { add(hs, 1); add((hs + 2) % kDtrHopsets + 1, 2); }
    return std::make_unique<DtrSynth>(cfg, sampleRate, txs, 915e6);
}

} // namespace dect2
