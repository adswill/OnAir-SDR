// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Small pieces of a front end that works on blocks: the samples checked and their power summed, and a filter that decimates.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>
#include <utility>

namespace dect2::dsp {

// y = x with silence where a value is not finite, and nothing beyond +-limit; returns the power sum of y. y may be x.
inline double cleanPower(const cf32* x, size_t n, cf32* y, float limit) {
    double total = 0;
    for (size_t i = 0; i < n; i += 1024) {
        const size_t m = std::min<size_t>(1024, n - i), m2 = 2 * m;
        const float* p = reinterpret_cast<const float*>(x + i);
        Vec8f s = {}, v;
        size_t k = 0;
        for (; k + 8 <= m2; k += 8) { DECT2_VEC_LOAD(v, p + k); s += v * v; }
        double sum = 0;
        for (int l = 0; l < 8; l++) sum += s[l];
        for (; k < m2; k++) sum += (double)p[k] * p[k];
        if (y != x) std::memcpy(static_cast<void*>(y + i), static_cast<const void*>(x + i), m * sizeof(cf32));
        if (!(sum <= (double)limit * limit)) {   // only then can one of them be bad, or beyond the limit
            sum = 0;
            for (size_t j = i; j < i + m; j++) {
                float re = y[j].real(), im = y[j].imag();
                if (!std::isfinite(re) || !std::isfinite(im)) re = im = 0;
                y[j] = cf32(std::clamp(re, -limit, limit), std::clamp(im, -limit, limit));
                sum += (double)y[j].real() * y[j].real() + (double)y[j].imag() * y[j].imag();
            }
        }
        total += sum;
    }
    return total;
}

// The taps of `stages` boxcars over D samples in a row: stages (D - 1) + 1 of them, unit gain at zero. This is the cascade of integrators and
// combs (CIC) as the filter that it is. The cascade touches every sample 2 x stages times, one after the other; the filter is worked out only for
// the samples that stay, in vector registers.
inline std::vector<float> cicTaps(int stages, int D) {
    D = std::max(1, D);
    std::vector<double> h{1.0};
    for (int s = 0; s < stages; s++) {
        std::vector<double> g(h.size() + (size_t)D - 1, 0.0);
        for (size_t i = 0; i < h.size(); i++) for (int k = 0; k < D; k++) g[i + (size_t)k] += h[i] / D;
        h.swap(g);
    }
    return {h.begin(), h.end()};
}

// A filter with real taps, and every D-th output of it; the first one comes after D samples. The same values however the input is cut.
class DecimFir {
public:
    void configure(std::vector<float> taps, int D) {   // taps[0] goes with the oldest sample
        h_ = std::move(taps);
        if (h_.empty()) h_.assign(1, 1.f);
        D_ = std::max(1, D);
        reset();
    }
    void reset() { re_.assign(h_.size() - 1, 0.f); im_ = re_; at_ = (size_t)D_ - 1; }
    // the outputs that n more samples complete; valid until the next call
    const std::vector<cf32>& process(const cf32* x, size_t n) {
        const size_t H = h_.size() - 1, T = H + n;
        re_.resize(T); im_.resize(T);
        float *re = re_.data() + H, *im = im_.data() + H;
        for (size_t i = 0; i < n; i++) { re[i] = x[i].real(); im[i] = x[i].imag(); }
        out_.clear();
        if (at_ < n) {
            const size_t cnt = (n - 1 - at_) / (size_t)D_ + 1;
            ore_.resize(cnt); oim_.resize(cnt); out_.resize(cnt);
            desamp(re_.data() + at_, D_, h_.data(), ore_.data(), (int)cnt, (int)H + 1);
            desamp(im_.data() + at_, D_, h_.data(), oim_.data(), (int)cnt, (int)H + 1);
            for (size_t i = 0; i < cnt; i++) out_[i] = cf32(ore_[i], oim_[i]);
            at_ += cnt * (size_t)D_;
        }
        at_ -= n;
        std::memmove(re_.data(), re_.data() + n, H * sizeof(float));
        std::memmove(im_.data(), im_.data() + n, H * sizeof(float));
        re_.resize(H); im_.resize(H);
        return out_;
    }

private:
    int D_ = 1;
    size_t at_ = 0;                                 // the sample of the next block that completes an output
    std::vector<float> h_{1.f}, re_, im_, ore_, oim_;
    std::vector<cf32> out_;
};

} // namespace dect2::dsp
