// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV, any raster: finds the picture carrier near the centre of the input and holds it at 0 Hz, phase and all, so the detector can take
// the part of the signal in phase with it. The carrier is sent in AM, USB, LSB and VSB alike and is the strongest line of the signal.
#pragma once
#include "atv_dsp.h"
#include "dect2/dsp/window_table.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace dect2::atvdsp {

class CarrierFollow {
public:
    static constexpr double kRangeHz = 50e3;     // how far off the transmitter may be
    // auto: search and follow; else the oscillator stays at `hz` and only the phase is taken from the signal
    void configure(double fs, bool automatic, double hz) {
        fs_ = fs; auto_ = automatic;
        int l = 10;
        while (l < 17 && (double)(1 << l) < 0.2 * fs) l++;
        log2n_ = l;
        car_ = cf32(0, 0); slow_ = cf32(0, 0); pow_ = all_ = 0; ph_ = 0; settled_ = 0; badN_ = 0; loopN_ = 0;
        carK_ = 1 - std::exp(-2 * kPi * 30 / fs); slowK_ = 1 - std::exp(-1 / (0.15 * fs));
        loopD_ = std::max(1, (int)std::lround(fs / 1000));
        const double fl = fs / loopD_, wn = 2 * kPi * 4;      // the loop: 4 Hz, critically damped, a step every ms
        kp_ = 2 * wn / fl; ki_ = wn * wn / fl / fs;
        re_.clear(); im_.clear();
        w_ = 2 * kPi * hz / fs; tracking_ = !automatic;
    }
    // go on from a frequency known already (the receiver changed its rate)
    void resume(double hz) { if (auto_) { w_ = 2 * kPi * hz / fs_; tracking_ = true; badN_ = 0; } }
    bool automatic() const { return auto_; }
    double hz() const { return w_ * fs_ / (2 * kPi); }
    // 0 .. 1: how still the carrier stands at 0 Hz: the slow mean of the narrow filter's output against its power. Low when there is no
    // carrier in the filter, only noise or picture, and when the oscillator is off
    float lock() const {
        if (!tracking_ || pow_ < 1e-20 || all_ < 1e-20) return 0.f;
        const double over = std::norm(slow_) / all_ * fs_ / (30 * kPi);      // against what noise alone leaves in the filter: 1 there
        return (float)(std::min(1.0, std::abs(slow_) / std::sqrt(pow_)) * std::min(1.0, over / 30));
    }
    bool locked() const { return tracking_ && settled_ > (size_t)(0.1 * fs_) && lock() > 0.5f; }

    // how many samples to put through mix() and detect() at a time: the loop corrects between them
    size_t step() const { return (size_t)loopD_; }
    // moves the carrier to 0 Hz, in place
    void mix(float* i, float* q, size_t n) {
        if (auto_ && !tracking_) { collect(i, q, n); if (!tracking_) return; }
        const double rc = std::cos(w_), rs = std::sin(w_);
        double c = std::cos(ph_), s = std::sin(ph_);
        for (size_t k = 0; k < n; k++) {
            const float i0 = i[k], cf = (float)c, sf = (float)s;
            i[k] = i0 * cf + q[k] * sf; q[k] = q[k] * cf - i0 * sf;
            const double c1 = c * rc - s * rs; s = s * rc + c * rs; c = c1;
        }
        ph_ = std::remainder(ph_ + w_ * (double)n, 2 * kPi);
    }
    // a sample after mix() and the sideband filter: the part in phase with the carrier
    float detect(cf32 z) {
        car_ += (z - car_) * (float)carK_;
        slow_ += (std::complex<double>(car_) - slow_) * slowK_;
        pow_ += (std::norm(car_) - pow_) * slowK_; all_ += (std::norm(z) - all_) * slowK_;
        settled_++;
        const float a = std::sqrt(std::norm(car_));
        if (auto_ && tracking_ && ++loopN_ >= loopD_) {
            loopN_ = 0;
            const double e = a > 1e-12f ? std::arg(car_) : 0;
            ph_ += kp_ * e; w_ += ki_ * e;
            if (settled_ > (size_t)(0.3 * fs_) && lock() < 0.35f) { if (++badN_ > 500) lost(); } else badN_ = 0;
        }
        return a > 1e-12f ? (z * std::conj(car_)).real() / a : 0.f;
    }

private:
    void lost() { tracking_ = false; badN_ = 0; settled_ = 0; re_.clear(); im_.clear(); }
    void collect(const float* i, const float* q, size_t n) {
        const size_t N = (size_t)1 << log2n_;
        const size_t take = std::min(n, N - re_.size());
        re_.insert(re_.end(), i, i + take); im_.insert(im_.end(), q, q + take);
        if (re_.size() < N) return;
        double tot = 0;
        const float* hann = dsp::hannTable(N);
        for (size_t k = 0; k < N; k++) {
            const float w = hann[k];
            re_[k] *= w; im_[k] *= w; tot += re_[k] * re_[k] + im_[k] * im_[k];
        }
        fftSplit(re_.data(), im_.data(), log2n_, false);
        const auto mag = [&](long b) { const size_t m = (size_t)((b + (long)N) % (long)N); return std::sqrt((double)re_[m] * re_[m] + (double)im_[m] * im_[m]); };
        const long r = (long)std::min(kRangeHz * (double)N / fs_, 0.45 * (double)N);
        long best = 0; double bs = -1;
        for (long b = -r; b <= r; b++) { const double v = mag(b) * (1 - 0.3 * std::fabs((double)b) / (double)std::max(1L, r)); if (v > bs) { bs = v; best = b; } }   // of two equals the nearer one
        const double m0 = mag(best), ml = mag(best - 1), mr = mag(best + 1);
        const double line = m0 * m0 + ml * ml + mr * mr;     // against the whole signal: a picture carrier is most of it, noise is spread
        if (line > 0.08 * tot * (double)N) {
            // Hann window: the place between two lines from their ratio
            double d = 0;
            if (mr > ml) { const double q2 = mr / m0; d = (2 * q2 - 1) / (q2 + 1); } else { const double q2 = ml / m0; d = -(2 * q2 - 1) / (q2 + 1); }
            w_ = 2 * kPi * ((double)best + std::min(0.6, std::max(-0.6, d))) / (double)N;
            tracking_ = true; settled_ = 0; badN_ = 0; ph_ = 0; car_ = cf32(0, 0); slow_ = 0; pow_ = all_ = 0;
        }
        re_.clear(); im_.clear();
    }
    double fs_ = 1; bool auto_ = false, tracking_ = false;
    int log2n_ = 10, loopD_ = 1, loopN_ = 0, badN_ = 0;
    double ph_ = 0, w_ = 0, carK_ = 0, slowK_ = 0, kp_ = 0, ki_ = 0, pow_ = 0, all_ = 0;
    size_t settled_ = 0;
    cf32 car_ = cf32(0, 0);
    std::complex<double> slow_ = 0;
    std::vector<float> re_, im_;
};

} // namespace dect2::atvdsp
