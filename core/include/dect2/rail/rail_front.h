// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Many narrow channels out of one capture: one overlapped transform for all of them, a power gate on its bins, and a small inverse transform only
// for the channels that carry something. On noise the cost is that of the one transform. Works on a fixed grid: the cutting of the input does not matter.
#pragma once
#include "dect2/common/ring.h"
#include <array>
#include <cstdint>
#include <vector>

namespace dect2::rail {

struct FrontPlan {
    double minRate = 48000;             // the channels come out at this rate or up to twice as fast
    double gateHz = 5000;               // the gate measures this far on either side of the channel's centre
    std::array<double, 2> passHz{};     // half the width (-6 dB) of the two filters a channel comes through; 0: only the first
};

class ChannelSink {
public:
    virtual ~ChannelSink() = default;
    // n new samples of an open channel through the first and the second filter; at: the time of the first one, in samples of the channel
    virtual void samples(int channel, const cf32* first, const cf32* second, size_t n, int64_t at) = 0;
    virtual void closed(int channel) = 0;   // the signal has gone: what comes next does not continue it
};

class ChannelBank {
public:
    static constexpr int kBins = 256, kHop = kBins / 2;
    struct Channel {
        int bin = 0;
        double residualHz = 0;          // what is left of the centre frequency: the channel's own 0 Hz lies this far above the wanted one
        bool open = false;
        int quiet = 0;
        double power = 0, floor = 0;    // in the gate's width
    };
    bool configure(double rate, const FrontPlan& plan, const std::vector<double>& offsetsHz);
    void reset();
    void feed(const cf32* x, size_t n, ChannelSink& sink);
    double outRate() const { return outRate_; }
    const std::vector<Channel>& channels() const { return ch_; }
    double levelDb(const Channel& c) const;   // dB below full scale
    static double snrDb(const Channel& c);    // in the gate's width

private:
    static constexpr int kPad = kHop + 2, kKeep = 3, kQuiet = 6, kFloorEvery = 16;
    struct Spectrum { std::vector<float> re, im; };   // kPad bins repeated at each end, so that a channel is always one run
    void hop(ChannelSink& sink);
    void floors(const Spectrum& s);
    double band(const Spectrum& s, int first, int count) const;
    void emit(int channel, int64_t hopNo, ChannelSink& sink);
    double rate_ = 0, outRate_ = 0;
    int log2n_ = 0, n_ = 0, gate_ = 0;
    size_t have_ = 0;
    int64_t hops_ = 0;
    std::vector<float> re_, im_;        // the samples of the next transform
    std::array<Spectrum, kKeep> past_;
    std::array<std::vector<float>, 2> hRe_, hIm_;
    std::vector<double> cells_, sorted_;
    std::vector<Channel> ch_;
};

} // namespace dect2::rail
