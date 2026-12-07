// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signal for the DTR hop follower. ASSUMPTION, NOT THE REAL FORMAT: only the channel grid is public. Everything else here (pseudo-random channel order per
// pass, fixed dwell and guard, 8-level FSK at 12.5 ksym/s with 2 kHz level steps, no framing) is invented so the detector can be tested. Nothing is transmitted.
// SynthConfig: snrDb = level of each transmitter over the noise in its 50 kHz channel; cfoHz = frequency offset of every transmitter; modeOpt[0] = scenario:
// 0 one hopset (modeOpt[1], 1..10, default 1), 1 two simultaneous hopsets (modeOpt[1] and modeOpt[1] + 3), 2 noise only; modeOpt[2] = dwell in 0.1 ms (default 100).
#pragma once
#include "dtr_tel.h"
#include "dect2/common/ring.h"
#include "dect2/engine/mode_synth.h"
#include <memory>
#include <random>
#include <vector>

namespace dect2 {

constexpr double kDtrGenSymbolRate = 12500.0, kDtrGenLevelStepHz = 2000.0;

struct DtrTx {
    int hopset = 1;          // 1..10
    double dwellMs = 10, guardMs = 0.5;   // one hop takes dwell + guard
    double cfoHz = 0;
    double startSec = 0.003;
    unsigned seed = 1;
};

class DtrGenerator {
public:
    // centreHz: the capture's centre; snrDb: each transmitter over the noise in a 50 kHz channel (noise is always added, even with no transmitter)
    DtrGenerator(double rate, double centreHz, const std::vector<DtrTx>& txs, double snrDb, unsigned seed = 7);
    ~DtrGenerator();
    void generate(cf32* out, size_t n);
    double noiseSigma() const { return sigma_; }
private:
    struct Tx;
    double fs_, centre_, sigma_;
    uint64_t pos_ = 0;
    std::vector<Tx> tx_;
    std::mt19937 rng_;
    std::normal_distribution<float> nd_{0.f, 1.f};
};

std::vector<cf32> dtrScene(double rate, double centreHz, double seconds, const std::vector<DtrTx>& txs, double snrDb, unsigned seed = 7);
std::unique_ptr<ModeSynth> makeDtrSynth(const SynthConfig& cfg, double sampleRate);

} // namespace dect2
