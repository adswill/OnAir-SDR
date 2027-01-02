// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Correlating a signal with a known code, for the cell searches: both with their real and imaginary parts apart, eight values at a time.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/decim_fir.h"
#include "dect2/dsp/strobe_bank.h"
#include <cstddef>
#include <vector>

namespace dect2::dsp {

struct SplitSignal {
    static constexpr size_t kPad = 32;   // zeros behind the end: the correlations read in eights
    std::vector<float> re, im;
    // every step-th sample of x, n of them
    void set(const cf32* x, size_t n, size_t step = 1) {
        re.assign(n + kPad, 0.f); im.assign(n + kPad, 0.f);
        for (size_t i = 0; i < n; i++) { re[i] = x[i * step].real(); im[i] = x[i * step].imag(); }
    }
};

// out = the sum of x conj(c) over n values, n a multiple of 8
void dotConj(const float* xr, const float* xi, const float* cr, const float* ci, int n, float* out);
inline cf32 correlate(const SplitSignal& x, size_t at, const SplitSignal& code, size_t codeAt, int n) {
    float o[2];
    dotConj(&x.re[at], &x.im[at], &code.re[codeAt], &code.im[codeAt], n, o);
    return cf32(o[0], o[1]);
}

// A whole block through a filter with real taps, 2 H + 1 of them, without delay (zeros before and after the block)
inline std::vector<cf32> filterBlock(const cf32* x, size_t n, std::vector<float> taps) {
    const size_t H = taps.size() / 2;
    DecimFir f;
    f.configure(std::move(taps), 1);
    std::vector<cf32> y;
    y.reserve(n + H);
    for (size_t at = 0; at < n; at += 4096) { const auto& o = f.process(x + at, std::min<size_t>(4096, n - at)); y.insert(y.end(), o.begin(), o.end()); }
    const std::vector<cf32> z(H, cf32(0, 0));
    const auto& o = f.process(z.data(), H);
    y.insert(y.end(), o.begin(), o.end());
    y.erase(y.begin(), y.begin() + (std::ptrdiff_t)H);
    return y;
}

}  // namespace dect2::dsp
