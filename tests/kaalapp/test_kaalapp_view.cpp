// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The pure helpers of the onair-kaal receive view: channel width of the profile, rounding a click to the step, snapping to the strongest carrier.
#include "settings.h"
#include <cmath>
#include <cstdio>
#include <vector>

namespace rxview {
double channelBandwidthHz(const kaalapp::Settings& s);
double snapToPeak(const std::vector<float>& spec, double centreHz, double spanHz, double hz, double halfRangeHz);
double roundToStep(double hz, double stepHz);
}

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main() {
    kaalapp::Settings s;
    s.tx.frame = 3; s.tx.bitrate = 16;
    CHECK(rxview::channelBandwidthHz(s) == 10e3);
    s.tx.bitrate = 24;
    CHECK(rxview::channelBandwidthHz(s) == 20e3);
    s.tx.frame = 4;
    CHECK(rxview::channelBandwidthHz(s) == 20e3);
    CHECK(std::fabs(rxview::roundToStep(144.80731e6, 12500) - 144.8125e6) < 1);
    std::vector<float> sp(1001, -90.f);   // 1 MHz span, 1 kHz per bin, centre 100 MHz
    sp[600] = -40.f;                       // 100.1 MHz
    CHECK(std::fabs(rxview::snapToPeak(sp, 100e6, 1e6, 100.09e6, 30e3) - 100.1e6) < 1);
    return fails ? 1 : 0;
}
