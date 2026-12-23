// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio FM: takes neighbouring FM stations off the digital sidebands. A station 200 kHz away covers a whole sideband and is often much
// stronger than it. It is an FM signal, so its envelope is constant, and the sideband under it fills only a known part of the band: the two
// are told apart by going back and forth between "the rest has a constant envelope" and "the digital part lies inside its band".
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/fftutil.h"
#include <cstddef>
#include <vector>

namespace dect2 { namespace hdr {

// Works on baseband at kRateFm with the carrier near zero; the output comes kDelay samples late, and is the input where no neighbour is found.
class AdjacentCanceller {
public:
    static constexpr int kSize = 4096, kHop = kSize / 2, kDelay = kHop;
    static constexpr int kReaches = 2;
    AdjacentCanceller();
    void reset();
    void process(const cf32* x, size_t n, std::vector<cf32>& out);   // appends to out
    bool active(int side) const { return on_[side]; }                // 0 below the carrier, 1 above; as of the last piece
private:
    void piece();
    bool clean(int side);
    Fft big_, small_;
    std::vector<float> window_, wide_[kReaches], narrow_[kReaches];     // sine window; the neighbour's band and the rest's, over kSize / 2 bins
    std::vector<cf32> in_, spec_, tail_, z_, d_, w_, spectrum_;
    bool on_[2] = {false, false};
};

}}
