// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The logic of the per-mode "Auto setup" button (mode_actions.cpp), without ImGui. Auto setup sets Auto gain, the
// mode's bandwidth and sample rate, and the fine frequency: this file finds the fine frequency.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace modeactions {

inline constexpr double kNarrowMaxMhz = 0.6;     // a capture this narrow or narrower holds one narrow signal; a wider one gets no snap
inline constexpr double kProminenceDb = 8.0;     // the peak must stand this far above the median of the search window
inline constexpr double kMaxWindowHz = 25e3;     // never move further: a crystal 25 kHz off is another station

// Looks for one signal near offsetHz in a DC-centred spectrum frame (bin n/2 is DC) and gives the middle of it in outHz.
// A flat or two-humped digital signal (TETRA, DMR, P25, NXDN) has its strongest bin anywhere, so the middle of the two
// half-level edges is used, not the peak. False leaves the frequency alone. outHz may be null.
inline bool refineOffsetHz(const std::vector<float>& dbfs, double sampleRate, double offsetHz, double windowHz, double* outHz) {
    const long n = (long)dbfs.size();
    if (n < 16 || !(sampleRate > 0) || !std::isfinite(offsetHz) || !std::isfinite(windowHz)) return false;
    const double binHz = sampleRate / (double)n;
    windowHz = std::min(windowHz, kMaxWindowHz);
    if (windowHz < 3 * binHz) return false;
    const double centreD = std::round(offsetHz / binHz + (double)n / 2);
    const double halfD = std::floor(windowHz / binHz);
    const double loD = std::max(1.0, centreD - halfD), hiD = std::min((double)n - 2, centreD + halfD);
    if (hiD - loD + 1 < 5) return false;
    const long lo = (long)loD, hi = (long)hiD;
    std::vector<float> sm;
    sm.reserve((size_t)(hi - lo + 1));
    for (long i = lo; i <= hi; ++i) sm.push_back((dbfs[i - 1] + dbfs[i] + dbfs[i + 1]) / 3.f);
    std::vector<float> sorted = sm;
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
    const float median = sorted[sorted.size() / 2];
    const long peak = (long)(std::max_element(sm.begin(), sm.end()) - sm.begin());
    const float top = sm[(size_t)peak];
    if (top - median < (float)kProminenceDb) return false;
    const float half = median + 0.5f * (top - median);
    long l = peak, r = peak;
    while (l > 0 && sm[(size_t)l - 1] >= half) --l;
    while (r + 1 < (long)sm.size() && sm[(size_t)r + 1] >= half) ++r;
    if (outHz) *outHz = ((double)lo + (double)(l + r) / 2.0 - (double)n / 2.0) * binHz;
    return true;
}

// Search window for a mode of this bandwidth: a tenth of it between 2 and 25 kHz; none (0) for a wide or unknown one.
inline double snapWindowHz(double bandwidthMhz) {
    if (!(bandwidthMhz > 0) || bandwidthMhz > kNarrowMaxMhz) return 0;
    return std::clamp(bandwidthMhz * 1e6 / 10, 2000.0, kMaxWindowHz);
}

} // namespace modeactions
