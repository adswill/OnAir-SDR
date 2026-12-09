// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The ImGui-free helpers of the receive view (tested by tests/kaalapp/test_kaalapp_view.cpp).
#include "rx_view.h"
#include "settings.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace rxview {

double channelBandwidthHz(const kaalapp::Settings& s) {
    const kaalapp::TxSettings& t = s.tx;
    return (t.frame == 4 || t.bitrate >= 24) ? 20e3 : 10e3;
}

double captureBoxHz(double signalBwHz) { return signalBwHz * 1.5; }

double signalPosHz(double centreHz, double cfoHz) { return centreHz + cfoHz; }

bool signalInBox(double, double cfoHz, double boxHz, double signalBwHz) {
    const double d = std::fabs(cfoHz) + signalBwHz / 2;   // the far edge of the signal from the box centre
    return d <= boxHz / 2 + 1e-9;
}

Box ghostBox(double hz, double stepHz, double boxHz) {
    const double c = roundToStep(hz, stepHz);
    return {c - boxHz / 2, c + boxHz / 2, c};
}

double roundToStep(double hz, double stepHz) { return stepHz > 0 ? std::round(hz / stepHz) * stepHz : hz; }

double snapToPeak(const std::vector<float>& spec, double centreHz, double spanHz, double hz, double halfRangeHz) {
    const size_t n = spec.size();
    if (n < 2 || spanHz <= 0) return hz;
    const double lo = centreHz - spanHz / 2, per = spanHz / (double)(n - 1);
    const long a = std::max(0L, (long)std::floor((hz - halfRangeHz - lo) / per)), b = std::min((long)n - 1, (long)std::ceil((hz + halfRangeHz - lo) / per));
    if (b < a) return hz;
    long best = a;
    for (long i = a; i <= b; i++) if (spec[(size_t)i] > spec[(size_t)best]) best = i;
    return lo + per * (double)best;
}

}  // namespace rxview
