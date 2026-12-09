// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sensors/subghz_pulse.h"
#include <algorithm>
#include <cmath>

namespace dect2::subghz {

namespace {
constexpr float kPi = 3.14159265358979f;

// The first-order arctangent (up to 0.07 rad off), in units of pi = 32768. It reads small angles up to 57 % larger than they are,
// and the tone jump of the classic FSK splitter is set for this scale: with an exact arctangent a narrow FSK at 1 Msps never reaches it.
float fastPhase(float im, float re) {
    const float y = std::fabs(im);
    if (re == 0 && y == 0) return 0;
    const float a = re >= 0 ? 8192 - 8192 * (re - y) / (re + y) : 24576 - 8192 * (re + y) / (y - re);
    return im < 0 ? -a : a;
}
}

float envelopePower(const uint8_t* iq, size_t samples, int32_t* out) {
    int64_t sum = 0;
    for (size_t k = 0; k < samples; k++) {
        const int i = 127 - iq[2 * k], q = 127 - iq[2 * k + 1];
        out[k] = i * i + q * q;
        sum += out[k];
    }
    const double mean = samples ? (double)sum / (double)samples : 0;
    return (float)(10 * std::log10(std::max(mean, 1.0)) - 42.1442);
}

void EnvelopeFilter::process(int32_t* data, size_t n) {
    constexpr int64_t a = 27986, b = 2391;   // Q15; a + 2b = 1, so a steady level comes out unchanged
    for (size_t k = 0; k < n; k++) {
        const int32_t x = data[k];
        state_ = ((a * state_) >> 15) + b * (x + last_);
        last_ = x;
        data[k] = (int32_t)((state_ + (1 << 14)) >> 15);
    }
}

void FmDemod::setCutoff(float ofNyquist) {
    const float k = std::tan(kPi * ofNyquist / 2);
    a_ = (1 - k) / (1 + k);
    b_ = k / (1 + k);
}

void FmDemod::process(const uint8_t* iq, size_t samples, int16_t* out) {
    for (size_t n = 0; n < samples; n++) {
        const int i = iq[2 * n] - 128, q = iq[2 * n + 1] - 128;
        const int re = i * lastI_ + q * lastQ_, im = q * lastI_ - i * lastQ_;
        lastI_ = i;
        lastQ_ = q;
        const float phase = fastPhase((float)im, (float)re);
        y_ = a_ * y_ + b_ * (phase + x_);
        x_ = phase;
        out[n] = (int16_t)std::clamp(y_, -32767.0f, 32767.0f);
    }
}

void Frontend::setFskMode(FskMode mode) {
    fm_.setCutoff(mode == FskMode::Classic ? 0.1f : 0.2f);
    detector_.setFskMode(mode);
}

float Frontend::process(const uint8_t* iq, size_t samples, uint32_t rate, const PackageSink& sink) {
    env_.resize(samples);
    freq_.resize(samples);
    const float level = envelopePower(iq, samples, env_.data());
    filter_.process(env_.data(), samples);
    fm_.process(iq, samples, freq_.data());
    detector_.process(env_.data(), freq_.data(), samples, rate, sink);
    return level;
}

void Frontend::reset() {
    filter_.reset();
    fm_.reset();
    detector_.reset();
}

}  // namespace dect2::subghz
