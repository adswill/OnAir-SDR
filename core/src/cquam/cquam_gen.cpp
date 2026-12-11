// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// AM stereo test signal (see cquam_gen.h).
#include "dect2/cquam/cquam_gen.h"
#include "dect2/cquam/cquam_rx.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <cmath>
#include <vector>
#include "dect2/common/mathconst.h"

namespace dect2 {

namespace {

using dect2::math::kPi;

class CquamSynth : public ModeSynth {
public:
    CquamSynth(const SynthConfig& s, double rate) : rate_(rate), noise_(11) {
        kind_ = s.modeOpt[0] >= 0 && s.modeOpt[0] <= 2 ? s.modeOpt[0] : 0;
        leftOff_ = s.modeOpt[1] == 1;
        carHz_ = -cquamTuning().tuneOffsetHz + s.modeVal[0] + s.cfoHz;
        fadeDepth_ = std::min(0.95, std::max(0.0, s.modeVal[1]));
        fadeHz_ = s.modeVal[2] > 0 ? s.modeVal[2] : 0.5;
        toneL_ = s.modeVal[3] > 0 ? s.modeVal[3] : 440.0;
        const double n10 = s.snrDb >= 99 ? 0 : kCquamSynthAmp * kCquamSynthAmp / std::pow(10.0, s.snrDb / 10);
        sigma_ = (float)std::sqrt(n10 * rate / 10000.0 / 2);
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        const double dt = 1.0 / rate_, a = kCquamSynthAmp;
        const double step = 2 * kPi * carHz_ * dt;
        for (size_t i = 0; i < n; i++) {
            std::complex<double> z(0, 0);
            if (kind_ != 2) {
                const double L = leftOff_ ? 0.0 : 0.35 * std::sin(2 * kPi * toneL_ * t_);
                const double R = 0.35 * std::sin(2 * kPi * toneL_ * 1.5 * t_ + 0.7);
                const double m = L + R;
                // plain AM: the mono mix on the envelope; C-QUAM: the quadrature part L - R plus the pilot
                const double q = kind_ == 0 ? (L - R) + kCquamPilotDepth * std::sin(2 * kPi * 25.0 * t_) : 0.0;
                const double fade = fadeDepth_ > 0 ? 1.0 - fadeDepth_ * (0.5 - 0.5 * std::cos(2 * kPi * fadeHz_ * t_)) : 1.0;
                z = cquamModulate(m, q) * (a * fade);
            }
            const std::complex<double> c(std::cos(ph_), std::sin(ph_));
            const std::complex<double> y = z * c;
            out[i] = cf32((float)y.real(), (float)y.imag());
            ph_ += step;
            if (ph_ > kPi) ph_ -= 2 * kPi; else if (ph_ < -kPi) ph_ += 2 * kPi;
            t_ += dt;
            if (t_ >= 1000.0) t_ -= 1000.0;   // the tones and the pilot are whole numbers of Hz: a jump by 1000 s is seamless for them
        }
        if (sigma_ > 0) noise_.add(out, n, sigma_);
    }
private:
    double rate_, carHz_ = 0, t_ = 0, ph_ = 0, fadeDepth_ = 0, fadeHz_ = 0.5, toneL_ = 440;
    int kind_ = 0;
    bool leftOff_ = false;
    float sigma_ = 0;
    genutil::NoiseSource noise_;
};


// 2nd-order Butterworth section at the 48 kHz audio rate (two in a row: 4th order)
struct Bq {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void set(double fs, double fc, bool high) {
        const double w = 2 * kPi * fc / fs, c = std::cos(w), sn = std::sin(w), al = sn / (2 * 0.70710678), a0 = 1 + al;
        if (high) { b0 = (1 + c) / 2 / a0; b1 = -(1 + c) / a0; b2 = b0; }
        else { b0 = (1 - c) / 2 / a0; b1 = (1 - c) / a0; b2 = b0; }
        a1 = -2 * c / a0; a2 = (1 - al) / a0;
    }
    double run(double x) { const double y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
};

class CquamTx : public ModeSynth {
public:
    CquamTx(const CquamTxConfig& c, double rate) : c_(c), rate_(rate) {
        const double bw = std::clamp(c.audioBwHz, 1000.0, 20000.0);
        for (auto* f : {&lpL_[0], &lpL_[1], &lpR_[0], &lpR_[1]}) f->set(kA, bw, false);
        for (auto* f : {&hpL_, &hpR_}) f->set(kA, 40, true);   // nothing near the 25 Hz pilot
        midRate_ = std::min(rate, 4 * kA);
        rs_.configure(kA, midRate_);
        step_ = midRate_ / rate;
        carStep_ = 2 * kPi * c.carrierHz / rate;
        pilot_ = c.stereo ? std::clamp(c.pilotPct, 0.0, 20.0) / 100 : 0;
        depth_ = std::clamp(c.depth, 0.0, 1.25);
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        for (size_t i = 0; i < n; i++) {
            while (pos_ + 1 >= (double)mid_.size()) more();
            const size_t k = (size_t)pos_;
            const float f = (float)(pos_ - (double)k);
            const cf32 v = mid_[k] + (mid_[k + 1] - mid_[k]) * f;
            out[i] = v * cf32((float)std::cos(ph_), (float)std::sin(ph_));
            ph_ += carStep_;
            if (ph_ > kPi) ph_ -= 2 * kPi; else if (ph_ < -kPi) ph_ += 2 * kPi;
            pos_ += step_;
        }
        const size_t drop = (size_t)pos_;   // keep the sample under pos_ for the interpolation
        if (drop > 4096) { mid_.erase(mid_.begin(), mid_.begin() + (long)drop); pos_ -= (double)drop; }
    }
private:
    static constexpr double kA = 48000.0;
    static constexpr int kBlock = 480;   // 10 ms of audio at a time
    CquamTxConfig c_;
    double rate_, midRate_ = kA, step_ = 1, pos_ = 0, ph_ = 0, carStep_ = 0, t_ = 0, pilot_ = 0, depth_ = 0.9;
    Bq lpL_[2], lpR_[2], hpL_, hpR_;
    ExactResampler rs_;
    std::vector<cf32> mid_, z48_;
    std::vector<float> st_;

    void more() {
        st_.assign(2 * kBlock, 0.f);
        if (c_.pull48k) c_.pull48k(st_.data(), kBlock);
        z48_.resize(kBlock);
        for (int i = 0; i < kBlock; i++) {
            double L, R;
            if (c_.pull48k) { L = std::clamp((double)st_[2 * i], -1.0, 1.0); R = std::clamp((double)st_[2 * i + 1], -1.0, 1.0); }
            else {   // test tones at full scale, so the depth applies to them as to the sound
                L = c_.testSound == 2 ? 0.0 : 0.78 * std::sin(2 * kPi * 440.0 * t_);
                R = c_.testSound == 1 ? 0.0 : 0.78 * std::sin(2 * kPi * 660.0 * t_ + 0.7);
            }
            if (!c_.stereo) L = R = 0.5 * (L + R);
            L = lpL_[1].run(lpL_[0].run(hpL_.run(L))) * 0.5 * depth_;
            R = lpR_[1].run(lpR_[0].run(hpR_.run(R))) * 0.5 * depth_;
            const double q = c_.stereo ? (L - R) + pilot_ * std::sin(2 * kPi * 25.0 * t_) : 0.0;
            const std::complex<double> z = cquamModulate(L + R, q) * (double)c_.level;
            z48_[(size_t)i] = cf32((float)z.real(), (float)z.imag());
            t_ += 1 / kA;
            if (t_ >= 1000.0) t_ -= 1000.0;   // whole numbers of Hz: seamless
        }
        if (rs_.passthrough()) mid_.insert(mid_.end(), z48_.begin(), z48_.end());
        else rs_.process(z48_.data(), z48_.size(), mid_);
    }
};
} // namespace

std::complex<double> cquamModulate(double sum, double diff) {
    const double i = std::max(0.0, 1 + sum);
    if (i <= 0) return {0, 0};
    const double phi = std::atan2(diff, i);
    return std::polar(i, phi);
}

std::unique_ptr<ModeSynth> makeCquamTxSynth(const CquamTxConfig& cfg, double sampleRate) {
    if (sampleRate < 8000) return nullptr;
    return std::make_unique<CquamTx>(cfg, sampleRate);
}

std::unique_ptr<ModeSynth> makeCquamSynth(const SynthConfig& cfg, double sampleRate) {
    if (sampleRate <= 0) return nullptr;
    return std::make_unique<CquamSynth>(cfg, sampleRate);
}

} // namespace dect2
