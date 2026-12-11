// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include <array>
#include <cstddef>

namespace dect2 {

struct LoraRawBandwidth {
    int setting;                  // persisted RX bandwidth code in whole kHz
    double hz;
    const char* label;
    std::size_t counter;          // the original 125/250/500 kHz counters are 0/1/2
};

// Keep the first four entries in their original TX preset order.
inline constexpr std::array<LoraRawBandwidth, 10> kLoraRawBandwidths{{
    {62,  62500,          "62.5 kHz",  3},
    {125, 125000,         "125 kHz",   0},
    {250, 250000,         "250 kHz",   1},
    {500, 500000,         "500 kHz",   2},
    {7,   500000.0 / 64,  "7.81 kHz",  4},
    {10,  500000.0 / 48,  "10.42 kHz", 5},
    {15,  500000.0 / 32,  "15.63 kHz", 6},
    {20,  500000.0 / 24,  "20.83 kHz", 7},
    {31,  31250,          "31.25 kHz", 8},
    {41,  500000.0 / 12,  "41.67 kHz", 9},
}};

inline const LoraRawBandwidth& loraRawBandwidth(int setting) {
    for (const auto& bw : kLoraRawBandwidths) if (bw.setting == setting) return bw;
    return kLoraRawBandwidths[setting <= 62 ? 0 : setting <= 125 ? 1 : setting <= 250 ? 2 : 3];
}

} // namespace dect2
