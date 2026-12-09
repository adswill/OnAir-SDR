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

Box ghostBox(double hz, double boxHz) {
    const double c = exactHz(hz);
    return {c - boxHz / 2, c + boxHz / 2, c};
}

double exactHz(double hz) { return std::round(hz); }

}  // namespace rxview
