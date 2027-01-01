// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Windows for spectra, worked out once per length and kept: a cosine per sample costs several times the FFT that follows.
#pragma once
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <vector>
#include "dect2/common/mathconst.h"

namespace dect2 {
namespace dsp {

// Hann window of n points, 0.5 - 0.5 cos(2 pi i / n). The table lives as long as the program: take the pointer before the loop.
inline const float* hannTable(size_t n) {
    static std::mutex mu;
    static auto& all = *new std::map<size_t, std::unique_ptr<float[]>>;   // never freed: detached workers may still read it at exit
    std::lock_guard<std::mutex> lk(mu);
    auto& t = all[n];
    if (!t) {
        t = std::make_unique<float[]>(n + 1);
        for (size_t i = 0; i < n; i++) t[i] = (float)(0.5 - 0.5 * std::cos(2 * math::kPi * (double)i / (double)n));
    }
    return t.get();
}

} // namespace dsp
} // namespace dect2
