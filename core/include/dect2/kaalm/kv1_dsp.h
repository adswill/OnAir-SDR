// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KV1 speech coder (kv1.h): linear prediction building blocks, 8 kHz, order 10.
#pragma once
#include <cstdint>

namespace dect2::kaalm::kv1 {

constexpr int kOrder = 10;

// Hamming-windowed autocorrelation LPC of n samples (lag window, white-noise floor, mild bandwidth expansion); a[0] = 1.
void lpcFromFrame(const float* x, int n, float a[kOrder + 1]);
// Line spectral frequencies (radians, ascending, in (0, pi)) of a[]; false when fewer than kOrder roots were found.
bool lpcToLsf(const float a[kOrder + 1], float lsf[kOrder]);
void lsfToLpc(const float lsf[kOrder], float a[kOrder + 1]);
// Sort and enforce a minimum spacing, so that every decoded vector gives a stable synthesis filter.
void stabilizeLsf(float lsf[kOrder]);
// Energy of the impulse response of 1/A(z) (power gain for a white excitation of unit variance).
double lpcPowerGain(const float a[kOrder + 1]);
// Weights of a LSF vector (large where two neighbours are close, i.e. at formant peaks).
void lsfWeights(const float lsf[kOrder], float w[kOrder]);

}  // namespace dect2::kaalm::kv1
