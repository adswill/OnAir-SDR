// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Small formulas on single values shared by the receivers: angles, decibels, sinc, soft bits, median.
// Files with another range, floor or accuracy keep their own version.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>
#include "dect2/common/mathconst.h"

namespace dect2 {
namespace dsp {

// An angle in radians brought into -pi..pi by whole turns; meant for angles a few turns away at most.
inline double wrapPi(double a) {
    while (a > math::kPi) a -= 2 * math::kPi;
    while (a < -math::kPi) a += 2 * math::kPi;
    return a;
}

// An angle in degrees brought into 0..360.
inline double wrap360(double deg) {
    deg = std::fmod(deg, 360.0);
    return deg < 0 ? deg + 360.0 : deg;
}

// A power ratio in dB; the floor of -300 dB keeps the logarithm of 0 finite.
inline double powerDb(double power) { return 10.0 * std::log10(std::max(power, 1e-30)); }

// sin(pi x) / (pi x), 1 at x = 0.
inline double sinc(double x) { return std::fabs(x) < 1e-12 ? 1.0 : std::sin(math::kPi * x) / (math::kPi * x); }

// A soft bit rounded to the symmetric 8 bit range of the Viterbi decoders.
inline int8_t softBit8(float v) { return (int8_t)std::clamp((int)std::lround(v), -127, 127); }

// The median, of an even count the upper one of the two in the middle; 0 without values.
inline double upperMedian(std::vector<double> v) {
    if (v.empty()) return 0;
    const auto middle = v.begin() + (std::ptrdiff_t)(v.size() / 2);
    std::nth_element(v.begin(), middle, v.end());
    return *middle;
}

} // namespace dsp
} // namespace dect2
