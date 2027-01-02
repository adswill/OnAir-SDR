// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mathematical and physical constants shared by every mode (previously redefined as a local kPi etc. in ~160 files).
// Only exact, full-precision values live here; modes that deliberately use a different pi (e.g. IS-GPS-200's
// 3.1415926535898) keep their own constant.
#pragma once
#include <cmath>
#include <complex>
#include <type_traits>

namespace dect2 {
namespace math {

// pi to double precision (same value as M_PI).
inline constexpr double kPi = 3.14159265358979323846;
// 1/sqrt(2) as the float literal used by the QPSK/constellation tables (0.70710678f).
inline constexpr float k1OverSqrt2f = 0.70710678f;
// Speed of light in vacuum, m/s (exact, SI definition).
inline constexpr double kSpeedOfLight = 299792458.0;

// A running phase brought back into 0 .. 2 pi. For loops over samples: std::fmod there is a library call that clang makes for every sample,
// also where the code asks for it only once the phase has grown large.
inline double wrapPhase(double ph) { return ph - 2 * kPi * std::floor(ph / (2 * kPi)); }

// The size of a complex sample. std::abs() is a call of hypotf there, which guards against values a radio never delivers (beyond 1e19, below 1e-19)
// and keeps the loop around it from running on vectors.
// A template so that only a complex sample fits: a plain number would otherwise turn into one without a word, an integer would come back as a float.
template <class T> requires std::is_same_v<T, std::complex<float>>
inline float mag(const T& z) { return std::sqrt(z.real() * z.real() + z.imag() * z.imag()); }

} // namespace math
} // namespace dect2
