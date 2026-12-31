// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner loops of the X-band receiver (xband_rx.cpp), which works on up to 220 million symbols a second: the mixer, the
// clock and carrier loops with the matched filter, and the soft bits. Each has an AVX2 copy picked at run time and a copy in 128-bit vectors (SSE2, NEON);
// tests/xband/test_xband_kernels.cpp holds them to plain code.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/xband/xband_tel.h"
#include <cstddef>
#include <cstdint>

namespace dect2::xband {

// The clock and carrier loops. Positions and phases are those of the next symbol's first strobe.
struct TrackState {
    XbMod mod = kXbQpsk;
    double spsNom = 2, tA = 0, tB = 0, cA = 0, cB = 0;    // samples a symbol, the gains of the clock (t) and of the carrier (c)
    double pos = 0, sps = 2;                              // where in the buffer, samples a symbol now
    double phase = 0, freq = 0;                           // radians, radians a sample
    float agc = 1, carrierLock = 0, meanAbs = 0, varAbs = 0;
    float midIm = 0, lastRe = 0, lastIm = 0;              // the strobes of the symbol before
};
constexpr int kTrackBlock = 8;

// Symbols out of x[0..len) until the filter would reach past the end; I and Q need room for len / sps + kTrackBlock values. The strobes of a
// block of eight symbols are taken with the clock and the carrier known at its start, the two loops then get the sum of the block's errors:
// eight symbols are short against both loops (0.005 to 0.008 of the symbol rate), and nothing in a block waits for the symbol before it.
size_t trackSymbols(TrackState& t, const dsp::StrobeBank& bank, const cf32* x, size_t len, float* I, float* Q);

// y[i] = x[i] turned by m.ph + i * m.step, the same values as dsp::BlockMixer::mix; y may be x
void mixBlock(dsp::BlockMixer& m, const cf32* x, size_t n, cf32* y);

// out[2k] = a[k] * ga and out[2k + 1] = b[k] * gb, rounded and held within -limit .. limit (at most 127)
void softPairs(const float* a, float ga, const float* b, float gb, int limit, size_t n, int8_t* out);

} // namespace dect2::xband
