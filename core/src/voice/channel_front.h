// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Front end of the narrow-band voice receivers (dPMR, NXDN, P25, D-STAR, M17, YSF): the channel is mixed to zero, decimated to about 100 kHz
// and brought to exactly 48 kHz by a windowed-sinc channel filter with 64 phases. Also the small level estimates their sync searches share.
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/common/ring.h"
#include "dect2/dsp/cic3.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace dect2::voice {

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
        inv_ = 1.0 / ((double)D_ * D_ * D_);
        lo_ = 1;
        loCount_ = 0;
        loStep_ = 1;
        if (rate > 0) tune(offsetHz);
        cic_.reset();
        decCount_ = 0;
        ring_.assign(kRing, cf32(0, 0));
        count_ = 0;
        step_ = fd_ / kOutRate;
        M_ = std::max(8, (int)std::ceil(lengthFactor * fd_ / transitionHz / 2));
        pos_ = M_ + 2;
    }

    // moves the oscillator without a jump of its phase
    void tune(double hz) { loStep_ = std::polar(1.0, -2 * math::kPi * hz / rate_); }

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

    // One input sample; true when it completes a decimated one in z.
    bool decimate(std::complex<double> x, cf32& z) {
        const std::complex<double> v = x * lo_;
        lo_ *= loStep_;
        if (++loCount_ >= 4096) {                   // the product's length drifts by rounding
            loCount_ = 0;
            lo_ /= std::abs(lo_);
        }
        cic_.integrate(v);
        if (++decCount_ < D_) return false;
        decCount_ = 0;
        const std::complex<double> c = cic_.comb(); // D^3 times the mean of the window; inv_ takes the gain out
        z = cf32((float)(c.real() * inv_), (float)(c.imag() * inv_));
        return true;
    }

    // One decimated sample; use(first, phase) is called for each 48 kHz output that can now be filtered: apply() with these two gives its value.
    template <class Use> void resample(cf32 z, Use&& use) {
        ring_[(size_t)(count_ & kMask)] = z;
        count_++;
        while (count_ > (int64_t)std::floor(pos_) + M_) {
            const int64_t base = (int64_t)std::floor(pos_);
            const int phase = std::min(kPhases - 1, (int)std::lround((pos_ - (double)base) * kPhases));
            pos_ += step_;
            use(base - M_ + 1, phase);
        }
    }

    template <class Tap> cf32 apply(const std::vector<Tap>& taps, int64_t first, int phase) const {
        const Tap* h = &taps[(size_t)phase * 2 * M_];
        const cf32* ring = ring_.data();
        cf32 acc(0, 0);
        for (int k = 0; k < 2 * M_; k++) acc += ring[(size_t)((first + k) & kMask)] * h[k];
        return acc;
    }

    // two filters over the same samples in one pass (twice apply() costs NXDN a sixth more CPU)
    void applyBoth(const std::vector<float>& tapsA, const std::vector<float>& tapsB, int64_t first, int phase, cf32& a, cf32& b) const {
        const float* ha = &tapsA[(size_t)phase * 2 * M_];
        const float* hb = &tapsB[(size_t)phase * 2 * M_];
        const cf32* ring = ring_.data();
        cf32 sumA(0, 0), sumB(0, 0);
        for (int k = 0; k < 2 * M_; k++) {
            const cf32 z = ring[(size_t)((first + k) & kMask)];
            sumA += z * ha[k];
            sumB += z * hb[k];
        }
        a = sumA;
        b = sumB;
    }

private:
    static constexpr int kRing = 8192, kMask = kRing - 1;
    double rate_ = 0, fd_ = 0, inv_ = 1;
    int D_ = 1, decCount_ = 0;
    std::complex<double> lo_{1, 0}, loStep_{1, 0};
    int loCount_ = 0;
    Cic3 cic_;
    std::vector<cf32> ring_;                        // decimated samples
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
