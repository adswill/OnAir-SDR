// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE front end: FM demodulator (complex samples to levels) and line / frame synchroniser (levels to 480-sample lines).
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2::muse {

// Root raised cosine of the channel (roll-off 0.1): impulse response, t in symbols, unit area
double rrcPulse(double t);

class FmDemod {
public:
    void configure(double sampleRate, double deviationHz);   // restarts
    void setOffset(double hz) { offset_ = hz; }
    // Appends one level per input sample to out; the result does not depend on how the input is split
    void process(const cf32* x, size_t n, std::vector<float>& out);

private:
    struct Fir {
        std::vector<float> taps, buf;
        void set(std::vector<float> t);
        void run(const float* in, size_t n, float* out);
    };
    double fs_ = 32e6, offset_ = 0, ncoPhase_ = 0;
    float scale_ = 1, lastI_ = 0, lastQ_ = 0;
    Fir lpI_, lpQ_, rx_;
    std::vector<float> i_, q_, fi_, fq_, d_;
};

class LineSync {
public:
    void configure(double sampleRate);   // restarts
    void reset();                        // forgets the signal, keeps the counters at zero
    void feed(const float* x, size_t n);

    std::function<void(const float* frame)> onFrame;   // kFrameSamples levels, from row 0
    std::function<void()> onLoss;

    bool locked() const { return locked_; }
    uint64_t lines() const { return lines_; }
    uint64_t missed() const { return missed_; }
    uint64_t locks() const { return locks_; }
    uint64_t reanchors() const { return reanchors_; }
    double periodErrorPpm() const;

private:
    struct Edge { float gain = 0, residual = 1e9f, mid = 128; };
    float at(double t) const;
    Edge measure(double t) const;
    double refine(double t, Edge& e) const;
    bool acquire();
    bool track();
    void putLine(double from, double to);

    std::vector<float> buf_;
    double sps_ = 32e6 / 16.2e6, nominal_ = 0, period_ = 0, pos_ = 16;
    bool locked_ = false, curClear_ = false, frameStarted_ = false;
    int curSign_ = 1, row_ = -1, consecutive_ = 0, windowLines_ = 0, windowMissed_ = 0;
    uint64_t lines_ = 0, missed_ = 0, locks_ = 0, reanchors_ = 0;
    std::vector<float> frame_, line_, prev_[2];
};

} // namespace dect2::muse
