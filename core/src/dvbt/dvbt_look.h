// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The short look with which the DVB-T receiver rests on noise: is there a cyclic prefix in this stretch of samples? For the three transform
// lengths and the four guard intervals the products of the samples one transform apart are added up symbol upon symbol, with their phase (the
// receiver's own search adds magnitudes, whose noise does not average out), and a guard interval's worth of them is compared with what noise of
// this spectrum gives. It therefore answers several dB below the level at which that search finds anything. A steady carrier adds the same
// value to every phase of the symbol, which is taken out. Impulses (ignition, switches) are brought down to the level of the rest first: a few
// samples far above it would be most of the power that the sums are compared with, and hide any prefix.
#pragma once
#include "dect2/dvbt/dvbt.h"
#include "dect2/dsp/window_table.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <vector>

namespace dect2::dvbt {

class PrefixLook {
public:
    static constexpr size_t kSamples = 7 * (8192 + 2048);   // native-rate samples of one look: six symbols of the longest mode and its lag
    struct Answer { bool yes = false; int mode = -1, gi = -1; double strength = 0, place = 0, turn = 0; };
    // strength: the share of the power that repeats; place: the sample of the stretch at which a prefix begins; turn: the phase of the repeat, in cycles

    Answer look(const std::complex<float>* x, size_t n) {
        Answer best;
        x = limited(x, n);
        double power = 0;
        for (size_t i = 0; i < n; i++) power += std::norm(x[i]);
        power /= (double)std::max<size_t>(1, n);
        if (!(power > 0) || !std::isfinite(power)) return best;
        const double colour = colourOf(x, n);
        double bestOver = 1;
        for (int m = 0; m < 3; m++) {   // 2K, 8K, 4K
            const int N = fftN(m);
            if (n < (size_t)(N + 3 * (N + N / 4))) continue;
            const size_t D = n - (size_t)N;
            re_.resize(D); im_.resize(D);
            const float* a = reinterpret_cast<const float*>(x);
            const float* b = reinterpret_cast<const float*>(x + N);
            float* pr = re_.data(); float* pi = im_.data();
            for (size_t i = 0; i < D; i++) {
                pr[i] = a[2 * i] * b[2 * i] + a[2 * i + 1] * b[2 * i + 1];
                pi[i] = a[2 * i + 1] * b[2 * i] - a[2 * i] * b[2 * i + 1];
            }
            for (int g = 0; g < 4; g++) {
                const int G = guardSamples(m, g), P = N + G;
                const size_t rows = D / (size_t)P;
                // whole symbols only, the newest ones
                const size_t from = D - rows * (size_t)P;
                fr_.assign((size_t)P, 0.f); fi_.assign((size_t)P, 0.f);
                float* fr = fr_.data(); float* fi = fi_.data();
                for (size_t r = 0; r < rows; r++) {
                    const float* qr = pr + from + r * (size_t)P; const float* qi = pi + from + r * (size_t)P;
                    for (int i = 0; i < P; i++) { fr[i] += qr[i]; fi[i] += qi[i]; }
                }
                double sr = 0, si = 0, mr = 0, mi = 0, top = 0, topAll = 0, tu = 0, tv = 0;
                int at = 0;
                for (int i = 0; i < P; i++) { mr += fr[i]; mi += fi[i]; }
                mr *= (double)G / P; mi *= (double)G / P;
                for (int i = 0; i < G; i++) { sr += fr[i]; si += fi[i]; }
                mag_.clear(); all_.clear();   // every eighth sum: they change slowly, and only their median is wanted
                for (int i = 0; i < P; i++) {
                    const double u = sr - mr, v = si - mi, q = u * u + v * v;
                    const double w = sr * sr + si * si;
                    if (q > top) { top = q; at = i; tu = u; tv = v; }
                    topAll = std::max(topAll, w);
                    if (i % 8 == 0) { mag_.push_back((float)q); all_.push_back((float)w); }
                    const int j = i + G < P ? i + G : i + G - P;
                    sr += fr[j] - fr[i]; si += fi[j] - fi[i];
                }
                const std::ptrdiff_t half = (std::ptrdiff_t)mag_.size() / 2;
                std::nth_element(mag_.begin(), mag_.begin() + half, mag_.end());
                const double count = (double)rows * G;
                const double noise = power * power * count * colour;        // the mean of |sum|^2 on noise of this spectrum
                std::nth_element(all_.begin(), all_.begin() + half, all_.end());
                const double middle = mag_[(size_t)half] / std::log(2.0);    // the same from the sums themselves (their median)
                const double middleAll = all_[(size_t)half] / std::log(2.0);   // and with the steady part left in: a strong late echo spreads
                                                                                // the prefix over half the symbol, whose mean is then no carrier
                // over: against what noise reaches once in some hundred thousand looks. The second condition is for what is not noise: the
                // sums of a modulated carrier or of an analogue picture wander everywhere, a prefix stands out at one place of the symbol
                const double over = std::min(top / (kOverNoise * noise), std::max(top / (kOverMiddle * middle), topAll / (kOverMiddle * middleAll)));
                if (over > bestOver) { bestOver = over; best.yes = true; best.mode = m; best.gi = g; best.strength = std::sqrt(top) / (count * power); best.place = (double)(from + (size_t)at); best.turn = std::atan2(tv, tu) / (2 * M_PI); }
            }
        }
        return best;
    }

private:
    static constexpr double kOverNoise = 20.0, kOverMiddle = 6.0;
    std::vector<float> re_, im_, fr_, fi_, mag_, all_;
    std::vector<std::complex<float>> seg_, lim_;
    std::vector<float> level_, sorted_;
    Fft fft_{kBins};
    static constexpr int kBins = 256;

    // The samples with every short block whose power is far above the usual one (the median of the blocks) scaled down to that; the samples
    // themselves when there is none. Noise and OFDM never come near the limit in a block of this length. A signal that begins inside the stretch
    // does, and keeps its prefix: both copies of it are scaled alike.
    const std::complex<float>* limited(const std::complex<float>* x, size_t n) {
        constexpr size_t kBlock = 32;   // 3.5 us at 8 MHz
        constexpr float kFar = 4.f;
        const size_t blocks = n / kBlock;
        if (blocks < 8) return x;
        level_.resize(blocks);
        const float* f = reinterpret_cast<const float*>(x);
        float top = 0;
        for (size_t b = 0; b < blocks; b++) {
            float s[8] = {0, 0, 0, 0, 0, 0, 0, 0};
            const float* q = f + 2 * kBlock * b;
            for (size_t i = 0; i < 2 * kBlock; i += 8) for (size_t l = 0; l < 8; l++) s[l] += q[i + l] * q[i + l];
            level_[b] = (s[0] + s[1]) + (s[2] + s[3]) + (s[4] + s[5]) + (s[6] + s[7]);
            top = std::max(top, level_[b]);
        }
        sorted_ = level_;
        std::nth_element(sorted_.begin(), sorted_.begin() + (std::ptrdiff_t)(blocks / 2), sorted_.end());
        const float usual = sorted_[blocks / 2];
        if (!(usual > 0) || !(top > kFar * usual)) return x;
        lim_.assign(x, x + n);
        for (size_t b = 0; b < blocks; b++) {
            if (!(level_[b] > kFar * usual)) continue;
            const float g = std::sqrt(usual / level_[b]);
            for (size_t i = b * kBlock; i < (b + 1) * kBlock; i++) lim_[i] *= g;
        }
        for (size_t i = blocks * kBlock; i < n; i++) lim_[i] = std::complex<float>(0.f, 0.f);   // less than a block
        return lim_.data();
    }

    // How much more the sums of noise with this spectrum spread than those of white noise: mean of the squared spectrum over the square of its
    // mean. Single carriers are cut off first, they do not spread (see above).
    double colourOf(const std::complex<float>* x, size_t n) {
        std::vector<double> s((size_t)kBins, 0.0);
        const size_t blocks = 64, step = n / blocks;
        if (step < (size_t)kBins) return 1.2;
        const float* hann = dsp::hannTable((size_t)kBins);
        for (size_t b = 0; b < blocks; b++) {
            seg_.assign(x + b * step, x + b * step + kBins);
            for (int i = 0; i < kBins; i++) seg_[(size_t)i] *= hann[i];
            fft_.forward(seg_.data());
            for (int i = 0; i < kBins; i++) s[(size_t)i] += std::norm(seg_[(size_t)i]);
        }
        double a = 0, q = 0;
        for (int i = 0; i < kBins; i++) {
            auto beside = [&](int d) { double v = 0; for (int k = 3; k < 6; k++) v += s[(size_t)((i + d * k + kBins) % kBins)]; return v / 3; };
            const double v = std::min(s[(size_t)i], 4.0 * std::max(beside(-1), beside(1)));   // a line stands alone, the slope of a filter does not
            a += v; q += v * v;
        }
        return a > 0 ? std::max(1.0, q * kBins / (a * a)) : 1.0;
    }
};

} // namespace dect2::dvbt
