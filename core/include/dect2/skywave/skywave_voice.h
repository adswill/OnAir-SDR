// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#pragma once
// The Skywave voice modulator: 8000 Hz audio to baseband around the dial frequency.
#include <algorithm>
#include <cmath>
#include <complex>

namespace dect2::skywave {

enum class VoiceMode { Usb, Lsb, Am, Fm };

inline const char* voiceModeId(VoiceMode m) { return m == VoiceMode::Lsb ? "lsb" : m == VoiceMode::Am ? "am" : m == VoiceMode::Fm ? "fm" : "usb"; }
inline double voiceBandwidthHz(VoiceMode m) { return m == VoiceMode::Am ? 6000 : m == VoiceMode::Fm ? 8000 : 3000; }

struct VoiceMod {
    VoiceMode mode = VoiceMode::Usb;
    float hist[65] = {};   // the last audio samples, for the Hilbert filter
    float angle = 0;

    std::complex<float> push(float v) {
        v = std::clamp(v, -1.f, 1.f);
        if (mode == VoiceMode::Am) return {0.5f + 0.5f * v, 0.f};
        if (mode == VoiceMode::Fm) {   // 2 kHz deviation fits 8 kS/s
            angle = std::remainder(angle + 6.2831853f * 2000.f * v / 8000.f, 6.2831853f);
            return std::polar(1.f, angle);
        }
        std::copy(hist + 1, hist + 65, hist);
        hist[64] = v;
        float q = 0;   // a 65 tap Hilbert transformer
        for (int k = 1; k <= 31; k += 2) {
            const float w = 0.54f + 0.46f * std::cos(3.14159265f * k / 32);
            q += 2.f / (3.14159265f * k) * w * (hist[32 - k] - hist[32 + k]);
        }
        return {hist[32], mode == VoiceMode::Lsb ? -q : q};
    }
};

}  // namespace dect2::skywave
