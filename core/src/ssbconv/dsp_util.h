// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Small helpers shared by the SSB conversation sources.
#pragma once
#include "dect2/ssbconv/ssbconv.h"
#include "dect2/dsp/fft_any.h"
#include <cmath>
#include <utility>
#include <vector>

namespace dect2::ssbconv::detail {
inline void fft(std::vector<cf>& a) { dsp::fftAny(a); }
}  // namespace dect2::ssbconv::detail
