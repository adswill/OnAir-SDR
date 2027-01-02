// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Front end of the narrow-band voice receivers (dPMR, NXDN, P25, D-STAR, M17, YSF): the channel is mixed to zero, decimated to about 100 kHz
// and brought to exactly 48 kHz by a windowed-sinc channel filter with 64 phases. Also the small level estimates their sync searches share.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/common/ring.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/dsp/tap_line.h"
#include "../dsp/decim_fir.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace dect2::voice {

// The feed loop of these receivers: n samples in pieces that end on a fixed grid of the sample count (so the cutting of the input does not
// matter), with the power summed and bad values silenced; take(x, k) gets each piece, and the report comes every quarter of a second. A piece
// lasts an eighth of a millisecond at most (a move of the oscillator takes effect with the next one, less than a symbol later).
constexpr size_t kPiece = 256;
template <class Rx, class Take> void feedPieces(Rx& m, const cf32* x, size_t n, Take&& take) {
    cf32 clean[kPiece];
    const size_t grid = std::clamp((size_t)(m.rate / 8000), (size_t)8, kPiece);
    for (size_t k = 0; n > 0; x += k, n -= k) {
        k = std::min(n, grid - (size_t)(m.nIn % (int64_t)grid));
        k = std::min(k, (size_t)std::max(1.0, std::ceil(m.nextReport) - (double)m.nIn));
        m.power += dsp::cleanPower(x, k, clean, 16.f);
        take(static_cast<const cf32*>(clean), k);
        m.nIn += (int64_t)k;
        if ((double)m.nIn >= m.nextReport) { m.nextReport += 0.25 * m.rate; m.report(); }
    }
}
// the same piece with the spectrum mirrored (I and Q swapped, or an inverted tuner)
inline void mirrorPiece(const cf32* x, size_t n, cf32* y) { for (size_t i = 0; i < n; i++) y[i] = std::conj(x[i]); }

class ChannelFront {
public:
    static constexpr double kOutRate = 48000;
    static constexpr int kPhases = 64;

    double midRate() const { return fd_; }          // after the decimation; 0 without an input rate
    int halfLength() const { return M_; }           // the filter has 2 * halfLength() taps a phase

    // Restarts at `rate` samples per second. The filter is 2 M taps long: M = lengthFactor * midRate / transitionHz / 2, 8 at least.
    void start(double rate, double offsetHz, double lengthFactor, double transitionHz) {
        rate_ = rate;
        D_ = std::max(1, (int)std::floor(rate / 100000.0));
        fd_ = rate > 0 ? rate / D_ : 0;
        lo_ = dsp::BlockMixer();
        if (rate > 0) tune(offsetHz);
        cic_.configure(dsp::cicTaps(3, D_), D_);
        count_ = 0;
        step_ = fd_ / kOutRate;
        M_ = std::max(8, (int)std::ceil(lengthFactor * fd_ / transitionHz / 2));
        size_ = 256;
        while (size_ < 2 * M_ + 64) size_ *= 2;
        re_.assign((size_t)size_ * 2, 0.f);
        im_ = re_;
        pos_ = M_ + 2;
    }

    // moves the oscillator without a jump of its phase
    void tune(double hz) { lo_.set(-2 * math::kPi * hz / rate_); }

    // The channel filter for every phase: a Blackman-windowed sinc, cutoff in cycles per sample of midRate(), unit gain at zero.
    // Tap k of a phase multiplies x[floor(p) - M + 1 + k]; t is its distance from the position p.
    void design(std::vector<float>& taps, double cutoff) const {
        taps.assign((size_t)kPhases * 2 * M_, 0.f);
        for (int ph = 0; ph < kPhases; ph++) {
            const double frac = (double)ph / kPhases;
            float* h = &taps[(size_t)ph * 2 * M_];
            double sum = 0;
            for (int k = 0; k < 2 * M_; k++) {
                const double t = (double)(k - M_ + 1) - frac;
                const double x = 2 * cutoff * t;
                const double s = std::fabs(x) < 1e-9 ? 1.0 : std::sin(math::kPi * x) / (math::kPi * x);
                const double w = 0.42 + 0.5 * std::cos(math::kPi * t / M_) + 0.08 * std::cos(2 * math::kPi * t / M_);
                const double v = std::fabs(t) < M_ ? 2 * cutoff * s * w : 0;
                h[k] = (float)v;
                sum += v;
            }
            for (int k = 0; k < 2 * M_; k++) h[k] /= (float)sum;
        }
    }

    // n input samples, kPiece at most (feedPieces()); use(z) is called for every decimated one they complete.
    template <class Use> void decimate(const cf32* x, size_t n, Use&& use) {
        cf32 v[kPiece];
        lo_.mix(x, n, v);
        for (const cf32 z : cic_.process(v, n)) use(z);
    }

    // One decimated sample; use(first, phase) is called for each 48 kHz output that can now be filtered: apply() with these two gives its value.
    template <class Use> void resample(cf32 z, Use&& use) {
        const size_t at = (size_t)(count_ & (size_ - 1));   // kept twice, so that the filter finds its samples in one piece
        re_[at] = re_[at + (size_t)size_] = z.real();
        im_[at] = im_[at + (size_t)size_] = z.imag();
        count_++;
        while (count_ > (int64_t)std::floor(pos_) + M_) {
            const int64_t base = (int64_t)std::floor(pos_);
            const int phase = std::min(kPhases - 1, (int)std::lround((pos_ - (double)base) * kPhases));
            pos_ += step_;
            use(base - M_ + 1, phase);
        }
    }

    cf32 apply(const std::vector<float>& taps, int64_t first, int phase) const {
        const float* h = &taps[(size_t)phase * 2 * M_];
        const size_t at = (size_t)(first & (size_ - 1)), n = (size_t)(2 * M_);
        return cf32(dsp::tapSum(&re_[at], h, n), dsp::tapSum(&im_[at], h, n));
    }

    // the same with complex taps (a filter that is not centred on zero)
    cf32 apply(const std::vector<float>& tapsRe, const std::vector<float>& tapsIm, int64_t first, int phase) const {
        const float *hr = &tapsRe[(size_t)phase * 2 * M_], *hi = &tapsIm[(size_t)phase * 2 * M_];
        const size_t at = (size_t)(first & (size_ - 1)), n = (size_t)(2 * M_);
        const float *re = &re_[at], *im = &im_[at];
        return cf32(dsp::tapSum(re, hr, n) - dsp::tapSum(im, hi, n), dsp::tapSum(re, hi, n) + dsp::tapSum(im, hr, n));
    }

private:
    double rate_ = 0, fd_ = 0;
    int D_ = 1;
    dsp::BlockMixer lo_;
    dsp::DecimFir cic_;
    int64_t size_ = 256;                            // of the ring: a power of two
    std::vector<float> re_ = std::vector<float>(512, 0.f), im_ = re_;   // decimated samples, twice
    int64_t count_ = 0;                             // decimated samples so far
    double pos_ = 0, step_ = 0;                     // of the next output, in decimated samples
    int M_ = 0;
};

// FM discriminator at 48 kHz: the frequency in Hz between the last sample and z
inline float discriminatorHz(cf32 z, cf32& last) {
    const cf32 d = z * std::conj(last);
    last = z;
    return (float)(std::atan2(d.imag(), d.real()) * ChannelFront::kOutRate / (2 * math::kPi));
}

// correlation coefficient of v with the symbols s
template <class Sym> float pearson(const float* v, const Sym* s, int n) {
    double mv = 0, ms = 0;
    for (int i = 0; i < n; i++) { mv += v[i]; ms += s[i]; }
    mv /= n; ms /= n;
    double c = 0, a = 0, b = 0;
    for (int i = 0; i < n; i++) { const double x = v[i] - mv, y = s[i] - ms; c += x * y; a += x * x; b += y * y; }
    return a > 0 && b > 0 ? (float)(c / std::sqrt(a * b)) : 0.f;
}

// least squares v = g * s + d
template <class Sym> void lsFit(const float* v, const Sym* s, int n, double& g, double& d) {
    double ms = 0, mv = 0;
    for (int i = 0; i < n; i++) { ms += s[i]; mv += v[i]; }
    ms /= n; mv /= n;
    double c = 0, a = 0;
    for (int i = 0; i < n; i++) { c += (s[i] - ms) * (v[i] - mv); a += (s[i] - ms) * (s[i] - ms); }
    g = a > 0 ? c / a : 0; d = mv - g * ms;
}

// the nearest of the four levels -3, -1, 1, 3
inline int nearestLevel(double v) { return v >= 2 ? 3 : v >= 0 ? 1 : v >= -2 ? -1 : -3; }

} // namespace dect2::voice
