// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// Demo signal of the NAVDAT mode for its tests and the built-in synthetic source, in memory only. RECEIVE ONLY MODE: NAVDAT carries safety
// messages, so this may not be offered for transmission and the mode may not appear in a transmit list.
#pragma once
#include "dect2/engine/mode_synth.h"
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

inline constexpr int kNavdatDemoText = 1, kNavdatDemoFile = 2;   // the message numbers
const std::string& navdatDemoText();                             // says that it is a test
const std::vector<uint8_t>& navdatDemoFile();                    // a zip with one text in it

// The text and the file in turn without an end: mode A, 10 kHz, 16-QAM, code rate 1/2, on the mode's default frequency; snrDb: in 10 kHz
std::unique_ptr<ModeSynth> makeNavdatSynth(const SynthConfig& cfg, double sampleRate);

} // namespace dect2
