// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/rail/rail_front.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>

namespace dect2::rail {
namespace {

constexpr double kOpenRatio = 1.7, kStayRatio = 1.45;   // over the noise, in the gate's width
constexpr double kFaintest = 1e-6;                      // a channel this far below the strongest one only holds that one's leftovers
constexpr double kHannPower = 0.375;

} // namespace

bool ChannelBank::configure(double rate, const FrontPlan& plan, const std::vector<double>& offsetsHz) {
    ch_.clear();
    rate_ = outRate_ = 0;
    if (!std::isfinite(rate) || rate < plan.minRate) return false;
    int down = 1;
    while (rate / (2 * down) >= plan.minRate) down *= 2;
    rate_ = rate;
    outRate_ = rate / down;
    n_ = kBins * down;
    log2n_ = 0;
    while ((1 << log2n_) < n_) log2n_++;
    const double binHz = rate / n_;
    gate_ = std::clamp((int)std::lround(plan.gateHz / binHz), 2, kHop - 1);

    // the filters: a windowed sinc as long as the overlap, kept as the bins around the channel
    const int taps = n_ / 2 + 1, mid = n_ / 4;
    std::vector<float> re, im;
    for (size_t f = 0; f < 2; f++) {
        hRe_[f].clear(); hIm_[f].clear();
        if (plan.passHz[f] <= 0) continue;
        re.assign((size_t)n_, 0.f); im.assign((size_t)n_, 0.f);
        const double cut = plan.passHz[f] / rate;
        double sum = 0;
        for (int i = 0; i < taps; i++) {
            const double t = i - mid, u = 2 * math::kPi * i / (taps - 1);
            const double v = (i == mid ? 2 * cut : std::sin(2 * math::kPi * cut * t) / (math::kPi * t)) * (0.42 - 0.5 * std::cos(u) + 0.08 * std::cos(2 * u));
            re[(size_t)i] = (float)v;
            sum += v;
        }
        fftSplit(re.data(), im.data(), log2n_, false);
        const float g = (float)(1 / (sum * n_));
        for (int k = -kHop; k < kHop; k++) {
            const size_t j = (size_t)((k + n_) % n_);
            hRe_[f].push_back(re[j] * g);
            hIm_[f].push_back(im[j] * g);
        }
    }
    for (double hz : offsetsHz) {
        Channel c;
        c.bin = (int)std::lround(hz / binHz);
        c.residualHz = c.bin * binHz - hz;
        ch_.push_back(c);
    }
    re_.resize((size_t)n_); im_.resize((size_t)n_);
    for (Spectrum& s : past_) { s.re.resize((size_t)(n_ + 2 * kPad)); s.im.resize((size_t)(n_ + 2 * kPad)); }
    reset();
    return true;
}

void ChannelBank::reset() {
    std::fill(re_.begin(), re_.end(), 0.f);
    std::fill(im_.begin(), im_.end(), 0.f);
    have_ = (size_t)n_ / 2;   // silence before the first sample, so that the first one comes out too
    hops_ = 0;
    for (Channel& c : ch_) { c.open = false; c.quiet = 0; c.power = c.floor = 0; }
}

double ChannelBank::levelDb(const Channel& c) const {
    return c.power > 0 ? 10 * std::log10(c.power / (kHannPower * n_ * (double)n_) + 1e-30) : -200;
}
double ChannelBank::snrDb(const Channel& c) {
    return c.floor > 0 && c.power > c.floor ? std::min(99.0, 10 * std::log10(c.power / c.floor - 1 + 1e-9)) : 0;
}

void ChannelBank::feed(const cf32* x, size_t n, ChannelSink& sink) {
    if (!n_ || rate_ <= 0) return;
    while (n > 0) {
        const size_t m = std::min(n, (size_t)n_ - have_);
        float *re = re_.data() + have_, *im = im_.data() + have_;
        for (size_t i = 0; i < m; i++) { re[i] = x[i].real(); im[i] = x[i].imag(); }
        x += m; n -= m; have_ += m;
        if (have_ < (size_t)n_) return;
        hop(sink);
        const size_t half = (size_t)n_ / 2;
        std::copy(re_.begin() + (std::ptrdiff_t)half, re_.end(), re_.begin());
        std::copy(im_.begin() + (std::ptrdiff_t)half, im_.end(), im_.begin());
        have_ = half;
    }
}

// The power of a run of bins, seen through a Hann window: a strong signal elsewhere in the capture stays where it is
double ChannelBank::band(const Spectrum& s, int first, int count) const {
    const float *re = s.re.data() + kPad + first, *im = s.im.data() + kPad + first;
    float sum[8] = {};
    int k = 0;
    for (; k + 8 <= count; k += 8) for (int l = 0; l < 8; l++) {
        const int i = k + l;
        const float a = 0.5f * re[i] - 0.25f * (re[i - 1] + re[i + 1]), b = 0.5f * im[i] - 0.25f * (im[i - 1] + im[i + 1]);
        sum[l] += a * a + b * b;
    }
    for (; k < count; k++) {
        const float a = 0.5f * re[k] - 0.25f * (re[k - 1] + re[k + 1]), b = 0.5f * im[k] - 0.25f * (im[k - 1] + im[k + 1]);
        sum[0] += a * a + b * b;
    }
    double total = 0;
    for (float v : sum) total += v;
    return total;
}

// The noise around each channel: the lower quarter of the powers of its neighbourhood, whatever is on the air there
void ChannelBank::floors(const Spectrum& s) {
    const int width = 2 * gate_ + 1, count = n_ / width;
    cells_.resize((size_t)count);
    for (int i = 0; i < count; i++) cells_[(size_t)i] = band(s, i * width, width);   // from 0 Hz up, then the negative half
    const double lift = 1 / (1 - 0.674 / std::sqrt(width / 1.5));                    // from the quartile of noise to its mean
    constexpr int kAround = 24;
    for (Channel& c : ch_) {
        const int at = (c.bin < 0 ? c.bin + n_ : c.bin) / width;
        sorted_.clear();
        if (count <= 2 * kAround + 1) sorted_ = cells_;
        else for (int k = -kAround; k <= kAround; k++) sorted_.push_back(cells_[(size_t)((at + k + count) % count)]);
        const auto q = sorted_.begin() + (std::ptrdiff_t)(sorted_.size() / 4);
        std::nth_element(sorted_.begin(), q, sorted_.end());
        c.floor = c.floor > 0 ? c.floor + 0.3 * (*q * lift - c.floor) : *q * lift;
    }
}

void ChannelBank::hop(ChannelSink& sink) {
    Spectrum& s = past_[(size_t)(hops_ % kKeep)];
    std::copy(re_.begin(), re_.end(), s.re.begin() + kPad);
    std::copy(im_.begin(), im_.end(), s.im.begin() + kPad);
    fftSplit(s.re.data() + kPad, s.im.data() + kPad, log2n_, false);
    for (std::vector<float>* v : {&s.re, &s.im}) {
        std::copy_n(v->begin() + n_, kPad, v->begin());
        std::copy_n(v->begin() + kPad, kPad, v->begin() + kPad + n_);
    }
    if (hops_ % kFloorEvery == 0) floors(s);
    double strongest = 0;
    for (Channel& c : ch_) {
        c.power = band(s, (c.bin < 0 ? c.bin + n_ : c.bin) - gate_, 2 * gate_ + 1);
        strongest = std::max(strongest, c.power);
    }
    for (size_t i = 0; i < ch_.size(); i++) {
        Channel& c = ch_[i];
        const bool on = c.power > c.floor * (c.open ? kStayRatio : kOpenRatio) && c.power > strongest * kFaintest;
        if (on) c.quiet = 0;
        else if (c.open) c.quiet++;
        if (on && !c.open) {
            c.open = true;
            for (int64_t h = std::max<int64_t>(0, hops_ - kKeep + 1); h < hops_; h++) emit((int)i, h, sink);   // the start of the burst lies before the gate's answer
        }
        if (!c.open) continue;
        emit((int)i, hops_, sink);
        if (c.quiet >= kQuiet) { c.open = false; c.quiet = 0; sink.closed((int)i); }
    }
    hops_++;
}

void ChannelBank::emit(int channel, int64_t hopNo, ChannelSink& sink) {
    const Spectrum& s = past_[(size_t)(hopNo % kKeep)];
    const int bin = ch_[(size_t)channel].bin, at = (bin < 0 ? bin + n_ : bin) + kPad - kHop;
    const float sign = (bin & 1) && (hopNo & 1) ? -1.f : 1.f;   // the turn of the channel's mixer over half a transform
    cf32 out[2][kHop];
    for (size_t f = 0; f < 2 && !hRe_[f].empty(); f++) {
        float re[kBins], im[kBins];
        const float *xr = s.re.data() + at, *xi = s.im.data() + at, *hr = hRe_[f].data(), *hi = hIm_[f].data();
        for (int k = 0; k < kBins; k++) {
            const int j = k ^ kHop;   // 0 Hz first, the negative half behind
            re[j] = sign * (xr[k] * hr[k] - xi[k] * hi[k]);
            im[j] = sign * (xr[k] * hi[k] + xi[k] * hr[k]);
        }
        fftSplit(re, im, 8, true);
        for (int k = 0; k < kHop; k++) out[f][k] = cf32(re[kHop + k], im[kHop + k]);
    }
    sink.samples(channel, out[0], out[1], kHop, hopNo * kHop - kHop / 2);
}

} // namespace dect2::rail
