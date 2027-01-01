// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The FFT for measurements and searches that keep their samples in one vector: in place, a power of two long, the plan of each length worked out once.
// Receivers that transform all the time use Fft (fftutil.h) or fftSplit (dsp_compat.h) on their own buffers.
#pragma once
#include <complex>
#include <cstddef>
#include <vector>

namespace dect2 {
namespace dsp {

// forward e^(-j...), not scaled; the inverse e^(+j...) is not scaled either
void fftAny(std::vector<std::complex<float>>& a, bool inverse = false);
void fftAny(std::vector<std::complex<double>>& a, bool inverse = false);
void fftAny(double* re, double* im, size_t n, bool inverse = false);

} // namespace dsp
} // namespace dect2
