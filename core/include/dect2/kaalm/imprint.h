// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M station mark: the transmitted signal draws the word KAAL on a waterfall display.
//
// The word is a 5x7 pixel font (4 letters, 6 columns each with the gap, 23 columns). Columns run along time, rows along frequency over
// the middle 80 % of the band. Orientation: on a normal waterfall (time scrolls down, newest at the top) the word reads bottom to top
// with the letter tops towards the low frequency edge (tilt the head left); the first letter is sent first.
// Letter pixels are dips of the carrier gain (Subtle / Normal / Bold = 2 / 3 / 5 dB); the background cells inside the word window are
// lifted (up to +2 dB) so the average power of every symbol stays constant. Pilots and the preamble symbol are never touched.
// Speed robust: the word is repeated at three time scales (4, 20 and 60 symbols = 0.19 s, 0.96 s and 2.9 s per pixel column) on a
// repeating schedule with a limited duty; a viewer sees the scale that matches the scroll speed of its waterfall.
#pragma once
#include "dect2/kaalm/ofdm.h"
#include <cstdint>

namespace dect2::kaalm {

struct ImprintConfig {
    bool enabled = true;                // the receiver learns strength and orientation from the control block and divides the mask out (receiver.cpp)
    float dipDb = 3;                    // Subtle 2, Normal 3, Bold 5 (imprintStrengthDb)
    float liftCapDb = 2;                // largest lift of the background cells
    double bandFraction = 0.8;          // share of the band the letter height covers (centred)
    int symPerCol[3] = {4, 20, 60};     // OFDM symbols per pixel column for the scales A (fast), B, C (slow)
    double periodSec[3] = {60, 240, 600};   // window repetition period of each scale
    bool flip = false;                  // letter tops towards the high frequency edge: for waterfalls that scroll with the newest row at the bottom
};

// Strength setting 0/1/2 (Subtle/Normal/Bold) to dip depth in dB. The dips cost the upper levels decode margin (measured with the mark on all
// the time, AWGN, 2x24, all levels: 2 dB = 1.0 dB, 4 dB = 2.5 dB, 7 dB = 5.5 dB), so the depths stay shallow; the real schedule is on about 26 % of the time.
inline float imprintStrengthDb(int strength) { return strength <= 0 ? 2.f : strength == 1 ? 3.f : 5.f; }

// Control block byte 81: 0 = no mark, else bits 0-1 = strength + 1 (1..3), bit 2 = flip. The receiver rebuilds the mask from it and the superframe counter.
uint8_t imprintCode(const ImprintConfig& c);
bool imprintFromCode(uint8_t code, ImprintConfig& c);   // false when the code says no mark

class Imprint : public FrameShaper {
public:
    static constexpr int kCols = 23, kRows = 7;
    explicit Imprint(const ImprintConfig& c);
    struct Where { int scale = -1; int col = 0; };   // scale -1 = no word at this symbol
    // Where the word is at the running symbol index g (frame * symbolsPerFrame + t).
    Where locate(uint64_t g) const;
    static bool pixel(int col, int row);             // true = letter pixel (dip)
    void shape(uint64_t frame, int t, std::vector<cf>& X, const OfdmLayout& L) const override;
    // Amplitude gain of every carrier of symbol t (t >= 1) of frame `frame`; 1 where the mark does not touch it. Shared by both ends.
    std::vector<float> gains(uint64_t frame, int t, const OfdmLayout& L) const;
    // The same per code cell for a whole frame; empty when no cell of the frame is touched.
    std::vector<float> cellGains(uint64_t frame, const OfdmLayout& L) const;
    // Window length and period of a scale in symbols.
    int windowSymbols(int scale) const { return cfg_.symPerCol[scale] * kCols; }
    int periodSymbols(int scale) const { return per_[scale]; }
private:
    ImprintConfig cfg_;
    int per_[3];
    bool windowExists(int scale, int64_t k) const;
    bool overlapsExisting(int scale, int64_t a, int64_t b) const;   // [a,b) against the windows of the scales with priority over `scale`
};

}  // namespace dect2::kaalm
