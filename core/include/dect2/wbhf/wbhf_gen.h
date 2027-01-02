// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wideband HF data, the sending side (MIL-STD-188-110D Appendix D): bytes to symbols with preamble and mini-probes, and symbols to samples.
#pragma once
#include "dect2/dsp/strobe_bank.h"
#include "dect2/wbhf/wbhf_codec.h"
#include <optional>
#include <span>
#include <vector>

namespace dect2::wbhf {

struct GenConfig {
    Mode mode;
    int tlcBlocks = 0;          // N, 0 - 255: level settling before the preamble
    int superFrames = 3;        // M, 1 - 32
    bool shortFixed = false;    // M = 1 only: one fixed symbol instead of nine
    bool eom = true;
    TableOptions tables;
};

// ---- Preamble, as 8PSK symbol numbers ----
// Appends one channel symbol: the di-bit's Walsh sequence on a scrambling sequence (fixedPn, countPn, widPn).
void preambleSymbol(const Bandwidth& b, const std::array<uint8_t, 256>& pn, int dibit, std::vector<uint8_t>& out);
// Appends the TLC blocks and the super-frames, without the mini-probe that follows for WID 1 - 13.
void preamble(const GenConfig& c, std::vector<uint8_t>& out);
size_t preambleSymbols(const GenConfig& c);   // how many, also without the mini-probe

// ---- Symbols ----
// The whole transmission: preamble, data and probes. Empty: no such mode or a value out of range. An empty message with no EOM sends no block.
std::vector<cf32> symbols(const GenConfig& c, std::span<const uint8_t> message);

// ---- Samples ----
// Root raised cosine, 35 %, at any sample rate; mean power 1. The middle of symbol k is at (k + kDelay) * rate / symbol rate samples.
class Modulator {
public:
    static constexpr int kDelay = 16;   // symbols on each side of the pulse
    static double spanHz(int kHz) { return 800.0 * kHz * 1.35; }   // from edge to edge
    // centreHz: where the signal sits; the default is the sub-carrier (300 + BW / 2 Hz), 0 Hz being the dial frequency of an upper sideband radio.
    // false: no such bandwidth or the signal does not fit into the sample rate
    bool configure(int kHz, double rate, std::optional<double> centreHz = {});
    void process(const cf32* sym, size_t n, std::vector<cf32>& out);   // appends the samples that are ready
    void flush(std::vector<cf32>& out);                                // the tail of the last symbols; the next ones start anew
private:
    static constexpr int kTaps = 2 * kDelay, kPhases = 256;
    std::vector<float> bank_;      // kPhases + 1 sets of taps, each value twice (firDot)
    std::vector<cf32> line_;       // the last kTaps symbols and the new ones
    double step_ = 0, frac_ = 0;   // symbols a sample; place between two symbols
    dsp::BlockMixer mixer_;
    bool mix_ = false;
};
std::vector<cf32> samples(const GenConfig& c, std::span<const uint8_t> message, double rate, std::optional<double> centreHz = {});

}   // namespace dect2::wbhf
