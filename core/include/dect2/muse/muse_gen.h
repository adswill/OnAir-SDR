// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE test signal: a smooth colour pattern and two tones (mode B: 1000 Hz left, 400 Hz right), FM modulated.
// Nothing is transmitted. No SynthConfig::modeOpt options.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/muse/muse_proto.h"
#include <memory>
#include <vector>

namespace dect2 {

constexpr double kMuseToneLeftHz = 1000, kMuseToneRightHz = 400;
constexpr int kMuseToneAmplitude = 8000;

// Colour of the test pattern at a point of the 1122 x 1032 picture, 0..1
void museTestColour(double x, double y, float rgb[3]);

// One transmitted frame without sound (pre-emphasised levels). The luminance sampling phase is frameNo & 1 for field 0
// and its opposite for field 1.
std::vector<float> museTestFrame(int frameNo);

// FM modulates a loop of line-rate levels to complex samples at amplitude 1. wobble adds a time-base error of 100 ns at
// about 100 Hz and 20 ns at about 15.7 kHz.
std::vector<cf32> museModulate(const std::vector<float>& levels, double sampleRate, bool wobble = false);

// The levels of the whole test loop: six frames with their sound
std::vector<float> museTestLoop();

std::unique_ptr<ModeSynth> makeMuseSynth(const SynthConfig& cfg, double sampleRate);

} // namespace dect2
