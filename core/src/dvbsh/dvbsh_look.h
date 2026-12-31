// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Is there a DVB-SH signal in a short window? One test for each waveform, both blind to the carrier offset: the guard intervals of SH-A (OFDM),
// and the pilot fields of SH-B (TDM), which are the same in every PL slot. The engine rests on them (dvbsh_engine.cpp); the OFDM receiver
// finds its symbols with the same guard interval search.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <vector>

namespace dect2 {
namespace dvbsh {

constexpr size_t kLookSamples = 80000;   // a window at the OFDM rate of the channel: eight symbols of 8K, 26 PL slots
constexpr double kFindGuard = 0.25;      // the correlation of the guard intervals the receiver starts at: -4.8 dB
constexpr double kLookGuard = 0.20;      // and the one a look answers at: the receiver then tries many windows

struct GuardFind {
    int mode = -1, guard = 0, start = 0;   // mode -1: nothing; start: where a guard interval begins in the window
    double metric = 0, phase = 0;          // of the correlation; the phase turns with the carrier offset over the useful symbol
};

struct SlotFind {
    int row = -1;                          // the index of the slot period, -1: nothing
    double metric = 0;                     // the correlation of the pilot fields with those of the next slot
};

// Every other sample of x behind a half-band filter (60 dB; it reaches kHalveReach samples to both sides), for a look at a narrow channel at a
// high input rate: what is left may be taken down to two thirds of its rate.
constexpr size_t kHalveReach = 11;
void halve(const cf32* x, size_t n, std::vector<cf32>& out);
// x with the carrier at `turns` cycles per sample brought to zero; `phase`: the carrier's at x[0], in cycles
void centre(const cf32* x, size_t n, double turns, std::vector<cf32>& out, double phase = 0);

class SignalLook {
public:
    // The samples both tests below look at, without impulses: those far above the median power are limited
    void load(const cf32* x, size_t n);
    // The FFT size and the guard interval whose correlation, folded over the symbols of the window, is highest and at least `least`
    GuardFind guards(double least);
    // The slot period (in samples) at which the window repeats itself in the two pilot fields of a slot, and only there
    SlotFind slots(const std::vector<double>& periods);
private:
    void lagProduct(int lag, int count);
    size_t n_ = 0;
    double power_ = 0;
    std::vector<float> run_, xr_, xi_, pw_, cr_, ci_, fr_, fi_, fe_, fe2_, br_, bi_;
};

} // namespace dvbsh
} // namespace dect2
