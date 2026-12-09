// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL station ID in the cyclic start position of one up chirp per sweep period (docs/KAAL-NEXT.md section 8).
// Mode 1 = 16 positions (4 bit/period), mode 2 = 256 positions (8 bit/period). Cycle: fast2, fast1 (the reverse of the classic sync pair, so a
// mode-0 decoder finds no sync), a reference up chirp at position 0, then the payload periods. Payload: 4-bit length-1, base-40 text (3 characters
// in 16 bits, a rest of 2 in 11, 1 in 6), CRC-16 (CCITT, init 0xFFFF) over those bits, zero padded to whole periods. Up to 16 characters.
#pragma once
#include "dect2/kaal/kaal_sweepid.h"
#include <complex>
#include <string>
#include <vector>

namespace dect2 {
namespace kaal {

constexpr int kPosMaxChars = 16;
inline int sweepPosCount(int mode) { return mode == 2 ? 256 : 16; }
inline int sweepPosBits(int mode) { return mode == 2 ? 8 : 4; }
inline int sweepPosPayloadPeriods(int mode) { return (4 + 86 + 16 + sweepPosBits(mode) - 1) / sweepPosBits(mode); }   // room for 16 characters
inline int sweepPosCycle(int mode) { return 3 + sweepPosPayloadPeriods(mode); }                                       // 30 (mode 1) / 17 (mode 2) periods

// Period kinds of one cycle: kSwFast2, kSwFast1, then 100 + start position for the reference (100) and every payload period. False when the
// text is empty, longer than 16 characters or has a character outside the ID alphabet.
bool sweepPosSymbols(const std::string& text, int mode, std::vector<int>& syms);
// Transmitted value at sample m of a period of the given kind (see above).
std::complex<double> sweepPosSampleAt(int kind, int mode, int m);

struct SweepPosResult {
    bool valid = false;
    int mode = 0;          // 1 or 2
    std::string text;
    float peakDb = 0;      // header peak over the mean of the detector
};
// Decodes the station text from 48 kHz samples (at least two cycles for a weak signal), trying both modes. Offsets of the carrier (a few
// hundred Hz) and of the clock are absorbed by the reference. Uses an FFT of the whole buffer: run it on a worker thread.
bool sweepPosDecode(const std::complex<float>* x, size_t n, SweepPosResult& r);

}  // namespace kaal
}  // namespace dect2
