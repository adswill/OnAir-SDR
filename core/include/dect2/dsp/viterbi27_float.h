// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The add-compare-select of the K = 7 Viterbi decoders with float soft values (HaLow, LTE, NB-IoT over satellite, GNSS messages), eight states at
// a time. The state is the last six input bits with the newest in bit 5: state ns comes from ((ns & 31) << 1) | x, x being the bit that
// drops out, and the encoder register is (input << 6) | old state.
#pragma once
#include <cstddef>
#include <cstdint>

namespace dect2::dsp {

// The sign each soft value takes in a branch: sg[i][x][ns], i the polynomial. one: the sign for a code bit of 1 (the other bit has the other sign)
struct K7Signs {
    int n = 0;
    alignas(32) float sg[3][2][64];
    K7Signs(const uint32_t* poly, int count, float one);   // up to three polynomials over the register bits 0 .. 6
};

// soft: n values a step; pm: the 64 metrics, updated; dec: 64 bytes a step, x for each new state (1 only when its branch is strictly greater).
// The soft values are added to the old metric one after the other. After a step the best metric is taken off all of them, always or (limit > 0)
// only when it is above the limit, and then not off metrics below -5e29 (states that cannot be reached yet).
void k7Forward(const K7Signs& s, const float* soft, size_t steps, float* pm, uint8_t* dec, float limit = 0);

} // namespace dect2::dsp
