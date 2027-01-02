// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Cell towers: small signal-processing helpers shared by the LTE, NR and GSM parts.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace dect2::cell {

// Arbitrary-ratio resampler (windowed sinc, table driven). Output sample n is taken at input position start + n * step (in input samples),
// after the input has been mixed down by shiftHz (relative to fsIn) and low-passed to cutoff (fraction of fsIn, 0 .. 0.5). Positions outside
// the input give 0.
class Resampler {
public:
    explicit Resampler(double cutoff, int halfLen = 0);   // halfLen 0: chosen from the cutoff
    void run(const cf32* x, size_t n, double start, double step, cf32* out, size_t nOut) const;
    int halfLen() const { return H_; }
private:
    double fc_;
    int H_;
    std::vector<float> tab_;   // the filter at 1/kOver input-sample steps over [-H, H]
    std::vector<float> bank_;  // the same taps phase by phase: row q (0..kOver) holds the 2H taps of fraction q / kOver, oldest input first, each twice
    static constexpr int kOver = 128;
};

// A polyphase resampler for a rational step p / q (7.68 MHz to 20 MHz is 48 / 125): the q filter phases are worked out once, so every output
// sample is one plain dot product of 2H taps. It is the same Blackman-windowed sinc as cell::Resampler, which interpolates its table per tap
// and per output sample and was most of the NR generator's time (0.7 x real time at 20 Msps with two cells).
struct PolyResampler {
    int H = 0, q = 0;
    long p = 0;
    std::vector<float> taps;   // q phases of 2H taps, tap k for the input sample c - H + 1 + k, in firDot's doubled layout
    bool build(double cutoff, double step) {
        for (int qq = 1; qq <= 4096; qq++) {
            const double pp = std::round(step * qq);
            if (pp >= 1 && std::fabs(pp / qq - step) < 1e-12) { q = qq; p = (long)pp; break; }
        }
        if (!q) return false;
        const double fc = std::max(0.005, std::min(0.5, cutoff));
        H = std::max(8, (int)std::ceil(4.0 / fc));
        taps.assign((size_t)q * 4 * (size_t)H, 0.f);
        for (int j = 0; j < q; j++) {
            const double fr = (double)j / q;
            for (int k = 0; k < 2 * H; k++) {
                const double t = fr + (double)(H - 1 - k);   // tau - i for i = c - H + 1 + k
                const double a = 2 * fc * t;
                const double sn = std::fabs(a) < 1e-9 ? 1.0 : std::sin(M_PI * a) / (M_PI * a);
                const double u = t / H;
                const double w = std::fabs(u) >= 1 ? 0.0 : 0.42 + 0.5 * std::cos(M_PI * u) + 0.08 * std::cos(2 * M_PI * u);
                const float v = (float)(2 * fc * sn * w);
                taps[(size_t)j * 4 * (size_t)H + 2 * (size_t)k] = v;
                taps[(size_t)j * 4 * (size_t)H + 2 * (size_t)k + 1] = v;
            }
        }
        return true;
    }
};

// Mix x by -hz (relative to rate) in place, starting with phase phase0 (radians); returns the phase after the last sample
double mixDown(cf32* x, size_t n, double hz, double rate, double phase0 = 0);

// Resample a whole block: in at fsIn mixed down by shiftHz, out at fsOut over [0, nOut) output samples starting at input position start,
// with step fsIn/fsOut * clockScale; the low-pass at bwHz/2 (one-sided)
std::vector<cf32> resampleBlock(const cf32* x, size_t n, double fsIn, double fsOut, double shiftHz, double bwHz, double start, size_t nOut, double clockScale = 1.0);

// Power spectrum (Welch, Hann) of nfft bins, fftshifted (bin 0 = -fs/2), linear power per bin
std::vector<float> welch(const cf32* x, size_t n, int nfft, int maxAvg = 400);

// next power of two >= n
int pow2At(int n);

} // namespace dect2::cell
