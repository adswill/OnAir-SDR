// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The coding chain of wideband HF data (MIL-STD-188-110D Appendix D), both ways, one interleaver block at a time: tail-biting code, repetition and
// puncturing, interleaver, symbol mapping, scrambling, Walsh symbols of WID 0. Bytes are sent most significant bit first.
// Soft bits are log likelihood ratios, positive for a 1; 0 means not received. Symbols and chips have mean power 1.
#pragma once
#include "dect2/wbhf/wbhf_tables.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2::wbhf {

struct Mode {
    int kHz = 3, wid = 6;
    Intl len = Intl::Short;
    int k = 7;   // constraint length, 7 or 9
};

class BlockCodec {
public:
    bool configure(const Mode& m);   // false: the standard has no such mode
    const Mode& mode() const { return mode_; }
    const Bandwidth& bandwidthRow() const { return *bw_; }
    const Waveform& waveformRow() const { return *wf_; }

    size_t inputBytes() const { return (size_t)il_->inputBits / 8; }
    size_t codedBits() const { return (size_t)il_->bits; }      // the soft bits decode() wants, in the order they are sent
    // A unit is a data frame of U symbols, or one Walsh symbol of 32 or 64 chips for WID 0. The scrambling starts again with every frame / block.
    int units() const { return units_; }
    int unitSymbols() const { return unitSymbols_; }
    int unitBits() const { return unitBits_; }

    void encodeBits(const uint8_t* bytes, std::vector<uint8_t>& coded);      // inputBytes() in, codedBits() out, one a byte
    void encode(const uint8_t* bytes, std::vector<cf32>& symbols);           // appends units() * unitSymbols() symbols, without probes

    // WID 1 - 13: n symbols of a data frame from symbol `first` on, channel and carrier removed; noise is E|n|^2. Writes n * bits per symbol values.
    void demap(const cf32* y, int first, int n, float noise, float* soft) const;
    // WID 0: one Walsh symbol, `index` its place in the block. Writes unitBits() values and returns the best correlation (the number of chips
    // when clean). alternate: the sequences of the last symbol of a block; a receiver that looks for the boundary compares the two.
    float demapWalsh(const cf32* chips, int index, bool alternate, float noise, float* soft) const;

    struct Quality { int errors = 0, counted = 0; };   // received bits that differ from the decoded block coded again
    Quality decode(const float* soft, std::vector<uint8_t>& bytes);          // bytes: replaced by inputBytes()

private:
    void viterbi(size_t n);

    Mode mode_;
    const Bandwidth* bw_ = nullptr;
    const Waveform* wf_ = nullptr;
    const Interleaver* il_ = nullptr;
    const Puncture* pu_ = nullptr;
    int units_ = 0, unitSymbols_ = 0, unitBits_ = 0;
    std::vector<uint8_t> scr_;       // scrambling values of a frame
    std::vector<cf32> map_;          // points by bit group, before the scrambling
    std::vector<float> re_, im_;     // the same for the demapper
    std::vector<float> walsh_;       // signs of the sequences: [alternate][value][chip]
    std::vector<uint8_t> in_, coded_, dec_;
    std::vector<float> pair_;
};

// Looks for the end of message 0x4B65A5B2 at any bit, also across blocks.
inline constexpr uint32_t kEom = 0x4B65A5B2u;
class EomFinder {
public:
    void reset() { *this = {}; }
    // Returns how many bits since reset() came before the pattern, or -1: not yet. Stops reading at the pattern.
    int64_t push(const uint8_t* bytes, size_t n);
private:
    uint32_t reg_ = 0;
    int64_t bits_ = 0;
};

}   // namespace dect2::wbhf
