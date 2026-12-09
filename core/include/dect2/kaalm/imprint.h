// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M station mark: the transmitted signal draws the word KAAL on a waterfall display.
//
// The word is a 5x7 pixel font (4 letters, 6 columns each with the gap, 23 columns). Columns run along time, rows along frequency over
// the middle 80 % of the band. Orientation: on a normal waterfall (time scrolls down, newest at the top) the word reads bottom to top
// with the letter tops towards the low frequency edge (tilt the head left); the first letter is sent first.
// Letter pixels are dips of the carrier gain (Subtle / Normal / Bold = 4 / 7 / 10 dB); the background cells inside the word window are
// lifted (up to +2 dB) so the average power of every symbol stays constant. Pilots and the preamble symbol are never touched.
// Speed robust: the word is repeated at three time scales (4, 20 and 60 symbols = 0.19 s, 0.96 s and 2.9 s per pixel column) on a
// repeating schedule with a limited duty; a viewer sees the scale that matches the scroll speed of its waterfall.
#pragma once
#include "dect2/kaalm/ofdm.h"
#include <cstdint>

namespace dect2::kaalm {

struct ImprintConfig {
    bool enabled = false;               // off in the core until the receiver knows the mask (levels above the base layer are amplitude sensitive); the app turns it on
    float dipDb = 7;                    // Subtle 4, Normal 7, Bold 10
    float liftCapDb = 2;                // largest lift of the background cells
    double bandFraction = 0.8;          // share of the band the letter height covers (centred)
    int symPerCol[3] = {4, 20, 60};     // OFDM symbols per pixel column for the scales A (fast), B, C (slow)
    double periodSec[3] = {60, 240, 600};   // window repetition period of each scale
};

// Strength setting 0/1/2 (Subtle/Normal/Bold) to dip depth in dB.
inline float imprintStrengthDb(int strength) { return strength <= 0 ? 4.f : strength == 1 ? 7.f : 10.f; }

class Imprint : public FrameShaper {
public:
    static constexpr int kCols = 23, kRows = 7;
    explicit Imprint(const ImprintConfig& c);
    struct Where { int scale = -1; int col = 0; };   // scale -1 = no word at this symbol
    // Where the word is at the running symbol index g (frame * symbolsPerFrame + t).
    Where locate(uint64_t g) const;
    static bool pixel(int col, int row);             // true = letter pixel (dip)
    void shape(uint64_t frame, int t, std::vector<cf>& X, const OfdmLayout& L) const override;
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
