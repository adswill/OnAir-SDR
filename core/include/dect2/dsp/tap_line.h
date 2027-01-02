// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A filter's memory: the last n values, always in one piece (each is kept twice, n places apart), and their sum with n taps. A ring that is
// read as ring[(pos + k) % n] divides once a tap, and the compiler cannot use vector registers on it.
#pragma once
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstring>
#include <vector>

namespace dect2::dsp {

// sum of x[k] h[k], k < n
inline float tapSum(const float* x, const float* h, size_t n) {
    Vec8f s = {}, a, b;
    size_t k = 0;
    for (; k + 8 <= n; k += 8) { DECT2_VEC_LOAD(a, x + k); DECT2_VEC_LOAD(b, h + k); s += a * b; }
    float r = 0;
    for (; k < n; k++) r += x[k] * h[k];
    return r + (((s[0] + s[4]) + (s[1] + s[5])) + ((s[2] + s[6]) + (s[3] + s[7])));
}

class TapLine {
public:
    void assign(size_t n) { n_ = n; pos_ = 0; v_.assign(2 * n, 0.f); }
    void clear() { assign(n_); }
    size_t size() const { return n_; }
    void push(float v) { v_[pos_] = v_[pos_ + n_] = v; pos_ = pos_ + 1 == n_ ? 0 : pos_ + 1; }
    const float* data() const { return v_.data() + pos_; }   // n values, the oldest first
    float sum(const float* h) const { return tapSum(data(), h, n_); }   // h[0] goes with the oldest value
private:
    size_t n_ = 0, pos_ = 0;
    std::vector<float> v_;
};

class TapLineC {   // the same for complex values
public:
    void assign(size_t n) { re_.assign(n); im_.assign(n); }
    void clear() { re_.clear(); im_.clear(); }
    size_t size() const { return re_.size(); }
    void push(std::complex<float> v) { re_.push(v.real()); im_.push(v.imag()); }
    std::complex<float> sum(const float* h) const { return {re_.sum(h), im_.sum(h)}; }
private:
    TapLine re_, im_;
};

} // namespace dect2::dsp
