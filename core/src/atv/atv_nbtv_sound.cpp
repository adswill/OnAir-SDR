// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sound carrier of analog TV, any raster: see atv_nbtv_sound.h.
#include "dect2/atv/atv_nbtv_sound.h"
#include "dect2/common/mathconst.h"
#include "dect2/atv/atv_card.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

namespace {
constexpr double kFs = 48000;
constexpr double kTau = 6.283185307179586;
}

double nbtvSoundWidthHz(const NbtvSoundConfig& c) {
    if (c.mod == kNbtvSoundOff) return 0;
    const double bw = std::max(100.0, c.audioBwHz);
    return c.mod == kNbtvSoundAm ? 2 * bw : 2 * (std::max(0.0, c.devHz) + bw);
}

double nbtvAudioDelaySec(double syncMs) { return std::min(10.0, std::max(0.0, syncMs) / 1000.0); }
double nbtvVideoDelaySec(double syncMs) { return std::min(10.0, std::max(0.0, -syncMs) / 1000.0); }

double NbtvSoundGen::Biquad::run(double x) {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

NbtvSoundGen::NbtvSoundGen(const NbtvSoundConfig& c) : c_(c) {
    // a 4th-order Butterworth low-pass at the audio bandwidth (two sections, Q 0.541 and 1.307)
    const double fc = std::min(std::max(100.0, c_.audioBwHz), 0.45 * kFs);
    const double w0 = kTau * fc / kFs, cw = std::cos(w0), sw = std::sin(w0);
    const double q[2] = {0.5411961, 1.3065630};
    for (int s = 0; s < 2; s++) {
        const double al = sw / (2 * q[s]), a0 = 1 + al;
        lp_[s].b0 = (1 - cw) / 2 / a0; lp_[s].b1 = (1 - cw) / a0; lp_[s].b2 = (1 - cw) / 2 / a0;
        lp_[s].a1 = -2 * cw / a0; lp_[s].a2 = (1 - al) / a0;
    }
    peP_ = c_.mod == kNbtvSoundWfm && c_.preemphUs > 0 ? std::exp(-1.0 / (c_.preemphUs * 1e-6 * kFs)) : 0;
    step_ = c_.rate > 0 ? kFs / c_.rate : 0;
    carrierStep_ = c_.rate > 0 ? kTau * c_.offsetHz / c_.rate : 0;
    a48_.assign((size_t)std::lround(std::min(10.0, std::max(0.0, c_.delaySec)) * kFs), 0.f);   // the delay: silence first
}

double NbtvSoundGen::programme() {
    const double t = (double)progN_++ / kFs;
    if (c_.prog == kNbtvProgCarrier) return 0;
    if (c_.prog == kNbtvProgMelody) {
        static const double notes[] = {523.25, 659.25, 783.99, 1046.5, 783.99, 659.25};
        const double len = 0.3;
        const int k = (int)std::floor(t / len);
        const double in = t - k * len, env = std::min(1.0, std::min(in, len - in) / 0.01);
        return 0.5 * env * std::sin(kTau * notes[k % 6] * t);
    }
    if (c_.prog == kNbtvProgBeep) {   // kAtvSyncFlashSec of tone after each whole second, with the test card's flash
        const double in = t - std::floor(t);
        if (in >= kAtvSyncFlashSec) return 0.0;
        return 0.5 * std::min(1.0, std::min(in, kAtvSyncFlashSec - in) / 0.004) * std::sin(kTau * (c_.toneHz > 0 ? c_.toneHz : 1000) * t);
    }
    // the tone with gaps: 0.75 s on, 0.25 s off, so a listener hears it is the programme and not a whistle
    const double in = std::fmod(t, 1.0);
    return in < 0.75 ? 0.5 * std::sin(kTau * (c_.toneHz > 0 ? c_.toneHz : 1000) * t) : 0.0;
}

void NbtvSoundGen::fill(size_t frames) {
    if (c_.pull) {
        pullBuf_.assign(frames * 2, 0.f);
        const int got = c_.pull(pullBuf_.data(), (int)frames);
        if (got < (int)frames) std::fill(pullBuf_.begin() + (long)std::max(0, got) * 2, pullBuf_.end(), 0.f);
    }
    for (size_t i = 0; i < frames; i++) {
        double x = c_.pull ? 0.5 * ((double)pullBuf_[2 * i] + (double)pullBuf_[2 * i + 1]) : programme();
        if (!std::isfinite(x)) x = 0;
        if (peP_ > 0) { const double y = (x - peP_ * pePrev_) / (1 - peP_); pePrev_ = x; x = y; }   // pre-emphasis: unity at low frequencies
        x = lp_[1].run(lp_[0].run(x));
        a48_.push_back((float)std::max(-1.0, std::min(1.0, x)));   // full scale is the full deviation or depth: no over-modulation
    }
}

void NbtvSoundGen::add(cf32* out, size_t n) {
    if (c_.mod == kNbtvSoundOff || c_.rate <= 0 || !out) return;
    const bool am = c_.mod == kNbtvSoundAm;
    const double devStep = kTau * c_.devHz / c_.rate;
    for (size_t i = 0; i < n; i++) {
        while (pos_ + 1 >= a48_.size()) fill(480);
        const double x = a48_[pos_] + frac_ * ((double)a48_[pos_ + 1] - (double)a48_[pos_]);
        frac_ += step_;
        while (frac_ >= 1) { frac_ -= 1; pos_++; }
        double amp = c_.level;
        if (am) { amp = c_.level * (1 + c_.depth * x) / (1 + c_.depth); ph_ += carrierStep_; }
        else ph_ += carrierStep_ + devStep * x;
        if (ph_ > kTau || ph_ < -kTau) ph_ = math::wrapPhase(ph_);
        out[i] += cf32((float)(amp * std::cos(ph_)), (float)(amp * std::sin(ph_)));
    }
    if (pos_ > 4800) { a48_.erase(a48_.begin(), a48_.begin() + (long)pos_); pos_ = 0; }
}

} // namespace dect2
