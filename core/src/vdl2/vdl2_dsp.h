// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sample-rate part of the VDL Mode 2 receiver: mixing, FIR filters and the cheap test in front of the burst search, on separate real and
// imaginary arrays and several samples at a time.
#pragma once
#include "dect2/common/ring.h"
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace vdl2dsp {

// Turns samples by a steadily growing phase. The phase is kept in double precision and set anew every kTab samples, so it does not drift.
class Mixer {
public:
    static constexpr int kTab = 64;
    void setStep(double radPerSample);                    // the phase goes on from where it is
    void setPhase(double rad) { rot_ = std::polar(1.0, rad); pos_ = 0; }
    void run(const float* xr, const float* xi, float* yr, float* yi, size_t n);
private:
    std::complex<double> rot_{1, 0}, block_{1, 0};       // the phase at the start of the table, and what one table adds to it
    int pos_ = 0;                                        // place in the table
    float tr_[kTab] = {1}, ti_[kTab] = {};
};

// out[i] = sum over k of h[k] * a[i * decim + k], for both arrays
void fir2(const float* ar, const float* ai, int decim, const float* h, int taps, float* outR, float* outI, size_t n);

// FIR filter with decimation over a stream (both parts); decim 1 and one tap: a copy
class Decimator {
public:
    void configure(std::vector<float> taps, int decim);
    float* roomR(size_t n) { re_.resize(hist_ + n); return re_.data() + hist_; }   // the next n input samples are written here ...
    float* roomI(size_t n) { im_.resize(hist_ + n); return im_.data() + hist_; }
    size_t run(size_t n, std::vector<float>& outR, std::vector<float>& outI);      // ... then filtered; returns the number of output samples
private:
    std::vector<float> h_, re_, im_;
    size_t hist_ = 0, skip_ = 0;
    int decim_ = 1;
};

constexpr int kTrainSyms = 16;
// What the search tests at one place t: s[q] = x[t + off[q]] for the 16 training symbols
struct SearchPlan {
    int off[kTrainSyms];
    float cr[kTrainSyms - 1], ci[kTrainSyms - 1];         // the turn that undoes the training sequence's step from symbol q to q + 1
};
// Bit i of the result: place i (0 .. 31) may pass the full test, i.e. its energy may be above floor3 (three times the noise floor) and spread over
// the whole sequence, and its differential correlation may reach thr. A clear bit is certain: the bounds are widened by far more than the
// rounding of these sums, so no place that the full test accepts is ever left out. xr[0 .. 31 + off[15]] must be readable.
uint32_t searchMask32(const float* xr, const float* xi, const SearchPlan& p, float floor3, float thr);

// The two decimation stages: M = D * (M / D) with D in front, shared by a group of neighbouring channels.
struct FrontGroup { double midHz = 0; int first = 0, count = 0; int taps = 0; };   // channels first .. first + count - 1 of the sorted offsets
struct FrontPlan { int D = 1; std::vector<FrontGroup> groups; double cost = 0; };
constexpr double kChanHalfHz = 24e3;                     // half of a channel's width with its tuning error
// The cheapest split for these channel offsets (ascending). D == 1: no first stage, one group with every channel, not mixed.
FrontPlan planFront(const std::vector<double>& offHz, double rate, int M);
std::vector<float> lowpass(int n, double cutoff);        // windowed-sinc low-pass (Blackman), unity gain at 0 Hz; cutoff as a fraction of the sample rate
std::vector<float> channelTaps(double fsIn, double fsOut);   // the per-channel filter in front of the last decimation (one tap when the rates are the same)
std::vector<float> groupTaps(double rate, int D, double halfHz, int taps);

} // namespace vdl2dsp
} // namespace dect2
