// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sample-rate loops of the ISM sensors and Sigfox receivers. Private to core/src/ism.
#pragma once
#include "dect2/common/ring.h"
#include <complex>
#include <cstddef>
#include <vector>

namespace dect2 {
namespace ismdsp {

// Copies n samples; when one of them is not finite, it becomes 0. Returns the sum of their powers.
double cleanCopy(const cf32* x, cf32* out, size_t n);

// Complex taps as two rows of floats, each value twice (one for the real part of a sample, one for the imaginary part)
struct ToneTaps {
    std::vector<float> re, im;
    void set(const float* taps, size_t n, double w);   // taps[i] * e^(j w i); taps null: all 1
};

// b[k] = the sum over i = at[k] .. at[k + 1] - 1 of x[i] * t[i - at[k]], for k < n
void blockSums(const cf32* x, const size_t* at, const ToneTaps& t, cf32* b, size_t n);

// Mixes by e^(j w i), filters with real taps and keeps every dec-th sample. The mixing is inside the taps, so only the samples that come
// out are worked on: y[k] = e^(j w k dec) * sum of taps[i] e^(j w i) x[k dec + i]. The phase goes on from call to call.
class ToneFir {
public:
    void configure(const std::vector<float>& taps, double w, size_t dec);
    void run(const cf32* x, cf32* y, size_t n);   // reads n * dec + taps - dec samples
private:
    ToneTaps t_;
    size_t dec_ = 1;
    std::complex<double> ph_{1, 0}, step_{1, 0};
};

} // namespace ismdsp
} // namespace dect2
