// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// VDL Mode 4 test signal: GFSK bursts on VHF channels (synthetic STDMA traffic).
#pragma once
#include "dect2/engine/mode_synth.h"
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 {

std::vector<uint8_t> vdl4SynthBurstBits(bool sync, uint32_t icao, int srcType, double lat, double lon, int altFt, const std::string& dlsText);
void vdl4RenderBits(const std::vector<uint8_t>& lineBits, cf32* out, int64_t outStart, size_t n, double rate, double start, double carHz, double amp, double phase);

std::unique_ptr<ModeSynth> makeVdl4Synth(const SynthConfig& cfg, double sampleRate);

} // namespace dect2
