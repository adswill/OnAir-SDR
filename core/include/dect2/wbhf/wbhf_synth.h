// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// Demo signal of the wideband HF data mode for its tests and the built-in synthetic source, in memory only. Receive only mode: this may not be
// offered for transmission.
#pragma once
#include "dect2/engine/mode_synth.h"
#include "dect2/wbhf/wbhf_codec.h"
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

struct WbhfDemo { wbhf::Mode mode; std::string text; };
const std::vector<WbhfDemo>& wbhfDemoMessages();   // in the order they are sent

// The messages with a pause between them, over and over, centred on the mode's default frequency; those too wide for the sample rate are left
// out. snrDb: in 48 kHz, whatever the bandwidth of the message
std::unique_ptr<ModeSynth> makeWbhfSynth(const SynthConfig& cfg, double sampleRate);

} // namespace dect2
