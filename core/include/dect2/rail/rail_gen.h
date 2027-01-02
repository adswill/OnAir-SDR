// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Demo signals for the ATCS and PTC receivers: for their tests and the built-in synthetic source, in memory only. RECEIVE ONLY MODES: these are
// safety radios of the railroads, so nothing here may be offered for transmission and neither mode may appear in a transmit list.
#pragma once
#include "rail_tel.h"
#include "dect2/engine/mode_synth.h"
#include <memory>

namespace dect2 {
namespace rail::gen {

using Bytes = std::vector<uint8_t>;

Bytes atcsDatagram(const std::string& to, const std::string& from, int label, const Bytes& data);   // digits without dots
Bytes atcsBits(const Bytes& datagram);                       // one 0 / 1 a byte, as on the air
std::vector<cf32> fsk(const Bytes& bits, double rate, double hz, double dev, double ppm = 0);   // 4800 bit/s, amplitude 1; dev < 0: the higher tone is a 1

Bytes ptcBits(int type, Bytes data, bool inverted);          // the data without its CRC
Bytes ptcWayside(uint64_t unit, int sequence, const Bytes& status);   // data of type 0x31; unit: 12 digits
std::vector<cf32> psk(const Bytes& bits, double rate, double hz, int baud, double ppm = 0);      // pi/4-DQPSK, amplitude 1

} // namespace rail::gen

// An endless loop of a few stations on several channels around the mode's default frequency; snrDb: in a channel's width (ATCS 12.5 kHz, PTC 25 kHz)
std::unique_ptr<ModeSynth> makeRailSynth(rail::System system, const SynthConfig& cfg, double sampleRate);

} // namespace dect2
