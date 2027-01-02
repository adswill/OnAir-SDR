// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/wbhf/wbhf_search.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace dect2::wbhf {
namespace {
constexpr double kBinHz = 18.75;        // a block is four channel symbols long
constexpr double kMaxHalfHz = 4750;     // enough of a wide signal: 21 dB of gain
}

void Search::configure(double rate, std::vector<SearchBand> bands) {
    rate_ = rate;
    n_ = (int)std::lround(rate / kBinHz);
    sel_ = std::move(bands);
    fwd_ = std::make_unique<Fft>(n_);
    small_[0] = std::make_unique<Fft>(256);
    small_[1] = std::make_unique<Fft>(512);
    x_.resize((size_t)n_);
    bands_.assign(sel_.size(), {});
    for (size_t i = 0; i < sel_.size(); i++) {
        Band& b = bands_[i];
        const double rs = sel_[i].bw->symbolRate;
        b.half = (int)(std::min(kMaxHalfHz, rs * (1 + kRollOff) / 2) / kBinHz);
        if (sel_[i].bw->kHz == 3) { b.freqs = 9; b.freqBins = 1; b.triple = 15.f; }   // the shortest code: no energy to lose between two frequencies
        b.m = b.half < 120 ? 256 : 512;
        b.shift = (int)std::lround(sel_[i].centreHz / kBinHz);
        for (int p = 0; p < 2; p++) {
            b.tmpl[p].resize((size_t)(2 * b.half + 1));
            for (int k = -b.half; k <= b.half; k++) {
                const double f = k * kBinHz / rs, edge = std::fabs(f) - (1 - kRollOff) / 2;
                const std::complex<double> w = std::polar(1.0, -2 * math::kPi * f);
                std::complex<double> sum = 0, turn = 1;
                for (int c = 0; c < sel_[i].bw->preambleChips; c += 4)
                    for (int j = 0; j < 4; j++, turn *= w)
                        sum += turn * std::polar(1.0, math::kPi / 4 * (fixedPn()[(size_t)(c + j) & 255] + kPreambleWalsh[p ? 3 : 0][j]));
                b.tmpl[p][(size_t)(k + b.half)] = cf32(std::conj(sum * (edge > 0 ? std::cos(math::kPi / 2 * edge / kRollOff) : 1.0)));
            }
        }
    }
    reset();
}

double Search::stepHz(int band) const { return bands_[(size_t)band].freqBins * kBinHz; }

void Search::reset() {
    for (auto& b : bands_) for (auto& p : b.past) p.assign((size_t)(6 * b.m / 4), 0.f);
}

void Search::peaks(const float* s, const uint8_t* f, int n, float limit, int band, bool single, double first, std::vector<Hit>& hits) const {
    const Band& b = bands_[(size_t)band];
    const int apart = b.m / 8;   // half a channel symbol
    const double step = stepSamples(band);
    for (int i = 0; i < n; i++) {
        if (s[i] < limit) continue;
        int top = i;
        for (int k = i + 1; k < n && k < top + apart; k++) if (s[k] > s[top]) top = k;
        hits.push_back({band, single, first + top * step, (f[top] - b.freqs / 2) * b.freqBins * kBinHz, s[top]});
        i = top + apart - 1;   // the loop adds one
    }
}

void Search::block(const cf32* x, int64_t start, std::vector<Hit>& hits) {
    std::copy(x, x + n_, x_.begin());
    fwd_->forward(x_.data());
    for (size_t i = 0; i < bands_.size(); i++) {
        Band& b = bands_[i];
        Fft& inv = *small_[b.m == 512];
        const int lag = b.m / 4, take = b.m / 8 * 5, skip = b.m / 16;
        cf32 y[512];
        for (int p = 0; p < 2; p++) {
            best_.assign((size_t)take, 0.f);
            which_.assign((size_t)take, 0);
            for (int f = 0; f < b.freqs; f++) {
                std::fill(y, y + b.m, cf32());
                const int mid = b.shift + (f - b.freqs / 2) * b.freqBins;
                const cf32* t = b.tmpl[p].data() + b.half;
                float total = 0;
                for (int k = -b.half; k <= b.half; k++) {
                    const cf32 a = x_[(size_t)(mid + k) & (size_t)(n_ - 1)], c = t[k];
                    const float re = a.real() * c.real() - a.imag() * c.imag(), im = a.real() * c.imag() + a.imag() * c.real();
                    y[(size_t)k & (size_t)(b.m - 1)] = {re, im};
                    total += re * re + im * im;
                }
                inv.inverse(y);
                const float g = total > 0 ? 1 / total : 0.f;   // the mean power of the output is `total`
                float* now;
                if (p == 0) {
                    auto& past = b.past[f];
                    const size_t keep = (size_t)(6 * lag);
                    past.erase(past.begin(), past.end() - (std::ptrdiff_t)keep);
                    past.resize(keep + (size_t)take);
                    now = &past[keep];
                } else {
                    pow_.resize((size_t)take);
                    now = pow_.data();
                }
                for (int k = 0; k < take; k++) now[k] = g * (y[skip + k].real() * y[skip + k].real() + y[skip + k].imag() * y[skip + k].imag());
                const float* s0 = p == 0 ? b.past[f].data() : now;
                for (int k = 0; k < take; k++) {
                    const float v = p == 0 ? s0[k] + s0[k + lag] + s0[k + 6 * lag] : s0[k];
                    if (v > best_[(size_t)k]) { best_[(size_t)k] = v; which_[(size_t)k] = (uint8_t)f; }
                }
            }
            const double step = (double)n_ / b.m, first = (double)start + (skip - (p == 0 ? 6 * lag : 0)) * step;
            peaks(best_.data(), which_.data(), take, p == 0 ? b.triple : kSingle, (int)i, p == 1, first, hits);
        }
    }
}

}   // namespace dect2::wbhf
