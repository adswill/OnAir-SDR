// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared by the receivers that work on a 12 kHz complex HF channel (cishf, w1a): the step from 24 kHz, and the engine's test signal.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/strobe_bank.h"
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
        if (!len_) { std::fill(out, out + n, cf32(0, 0)); return; }
        static const std::vector<float> kTable = table();
        for (size_t i = 0; i < n; i++) {
            // 12-tap windowed-sinc interpolation of the 12 kHz signal (the signal is narrower than 6 kHz, so the images are small)
            const size_t b = (size_t)pos_;
            const float* h = &kTable[(size_t)((pos_ - (double)b) * kPhases + 0.5) * kSpan];
            const float* x = reinterpret_cast<const float*>(&sig_[b]);   // sig_ carries kSpan - 1 samples more, of its other end
            float re = 0, im = 0;
            for (int k = 0; k < kSpan; k++) { re += x[2 * k] * h[k]; im += x[2 * k + 1] * h[k]; }
            out[i] = cf32(re, im) * 0.5f;
            pos_ += step_;
            if (pos_ >= (double)len_) pos_ -= (double)len_;
        }
        turn_.mix(out, n, out);
    }
protected:
    void start(std::vector<cf32> signal, double signalRate) {
        len_ = signal.size();
        sig_.clear();
        if (!len_) return;
        sig_.reserve(len_ + kSpan - 1);
        for (size_t k = 0; k < len_ + kSpan - 1; k++) sig_.push_back(signal[(k + 5 * len_ - 5) % len_]);   // the first tap is 5 samples before the output
        step_ = signalRate / rate_;
        turn_.ph = 0;
        turn_.set(-2 * kPi * 20000.0 / rate_);   // the dial sits 20 kHz below the radio's centre
    }
private:
    static constexpr int kSpan = 12, kPhases = 1024;
    static std::vector<float> table() {   // (kPhases + 1) x kSpan
        std::vector<float> h;
        for (int p = 0; p <= kPhases; p++)
            for (int k = -5; k <= 6; k++) {
                const double t = k - (double)p / kPhases;
                const double sinc = std::fabs(t) < 1e-9 ? 1.0 : std::sin(kPi * t) / (kPi * t);
                h.push_back((float)(sinc * (0.5 + 0.5 * std::cos(kPi * t / 6.5))));
            }
        return h;
    }
    double rate_, step_ = 0, pos_ = 0;
    std::vector<cf32> sig_;
    size_t len_ = 0;
    dsp::BlockMixer turn_;
};

} // namespace dect2::hf12k
