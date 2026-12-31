// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner step of the GNSS satellite search: the correlation power of one code against one stretch of samples, for all code phases at one Doppler bin.
// Product of the spectra, inverse FFT and power in one call that goes through the data twice, eight columns side by side.
#pragma once
#include <vector>

namespace dect2 {

class GnssCorrelator {
public:
    static constexpr int kMinLog2 = 10, kMaxLog2 = 15;
    void init(int log2n);
    int size() const { return n_; }
    // P[i] += |y[i]|^2, i = 0 .. N-1, where y[i] = sum over f of X[(f + q) mod N] conj(C[f]) exp(+j 2 pi f i / N) (not divided by N)
    void addPower(const float* xRe, const float* xIm, const float* cRe, const float* cIm, int q, float* P);
private:
    int n_ = 0, n1_ = 0, n2_ = 0;               // N = n1 n2: n1 rows of n2 bins
    std::vector<float> tw1_, tw2_;              // twiddles of the two short transforms, pass after pass
    std::vector<float> twStart_, twStep_;       // exp(j 2 pi b k / N) between them, by group of eight columns: see init()
    std::vector<float> mid_;                    // the half-way data: by group of eight outputs k, then b, re and im of eight each
    std::vector<float> wrapRe_, wrapIm_;        // the one row that crosses the end of the spectrum
    std::vector<const float*> rowRe_, rowIm_;
};

// The largest of P (N values, a multiple of eight; the first one when several are equal), where it is, and the sum of all
void gnssPeakAndSum(const float* P, int N, float& peak, int& at, double& sum);

} // namespace dect2
