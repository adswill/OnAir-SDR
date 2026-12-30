// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared by the receivers that work on a 12 kHz complex HF channel (cishf, w1a): the step from 24 kHz, and the engine's test signal.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/engine/mode_synth.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <utility>
#include <vector>

namespace dect2::hf12k {
constexpr double kPi = 3.14159265358979323846;

// 24 kHz -> 12 kHz complex: windowed-sinc low-pass at 5.6 kHz, every second output
class Half {
public:
    Half() {
        const int c = kTaps / 2;
        double s = 0;
        for (int i = 0; i < kTaps; i++) {
            const double t = i - c, fc = 5600.0 / 24000.0;
            const double v = t == 0 ? 2 * fc : std::sin(2 * kPi * fc * t) / (kPi * t);
            h_[i] = (float)(v * (0.42 - 0.5 * std::cos(2 * kPi * i / (kTaps - 1)) + 0.08 * std::cos(4 * kPi * i / (kTaps - 1))));
            s += h_[i];
        }
        for (float& v : h_) v = (float)(v / s);
        reset();
    }
    void reset() { std::fill(std::begin(d_), std::end(d_), cf32(0, 0)); w_ = 0; odd_ = false; }
    void process(const std::vector<cf32>& in, std::vector<cf32>& out) {
        for (const cf32& x : in) {
            d_[w_] = d_[w_ + kTaps] = x;
            w_ = (w_ + 1) % kTaps;
            odd_ = !odd_;
            if (!odd_) continue;
            cf32 acc(0, 0);
            for (int i = 0; i < kTaps; i++) acc += d_[w_ + i] * h_[i];
            out.push_back(acc);
        }
    }
private:
    static constexpr int kTaps = 63;
    float h_[kTaps];
    cf32 d_[2 * kTaps];
    int w_ = 0;
    bool odd_ = false;
};

// Plays a 12 kHz signal in a loop at the radio's rate, 20 kHz above the dial.
class LoopSynth : public ModeSynth {
public:
    explicit LoopSynth(double rate) : rate_(rate) {}
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        const size_t L = sig_.size();
        if (!L) { std::fill(out, out + n, cf32(0, 0)); return; }
        for (size_t i = 0; i < n; i++) {
            // 12-tap windowed-sinc interpolation of the 12 kHz signal (the signal is narrower than 6 kHz, so the images are small)
            const double fl = std::floor(pos_);
            const double fr = pos_ - fl;
            const long b = (long)fl;
            cf32 acc(0, 0);
            for (int k = -5; k <= 6; k++) {
                const double t = k - fr;
                const double sinc = std::fabs(t) < 1e-9 ? 1.0 : std::sin(kPi * t) / (kPi * t);
                const double win = 0.5 + 0.5 * std::cos(kPi * t / 6.5);
                acc += sig_[(size_t)(((b + k) % (long)L + (long)L) % (long)L)] * (float)(sinc * win);
            }
            out[i] = acc * rot_ * 0.5f;
            rot_ *= rotStep_;
            if ((++cnt_ & 1023) == 0) rot_ /= std::abs(rot_);
            pos_ += step_;
            if (pos_ >= (double)L) pos_ -= (double)L;
        }
    }
protected:
    void start(std::vector<cf32> signal, double signalRate) {
        sig_ = std::move(signal);
        step_ = signalRate / rate_;
        rot_ = cf32(1, 0);
        const double w = -2 * kPi * 20000.0 / rate_;   // the dial sits 20 kHz below the radio's centre
        rotStep_ = cf32((float)std::cos(w), (float)std::sin(w));
    }
private:
    double rate_, step_ = 0, pos_ = 0;
    std::vector<cf32> sig_;
    cf32 rot_, rotStep_;
    uint32_t cnt_ = 0;
};

} // namespace dect2::hf12k
