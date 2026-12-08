// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Reed-Solomon (255,223) of CCSDS 131.0-B: field x^8+x^7+x^2+x+1, generator roots (a^11)^112 .. (a^11)^143, symbols in the conventional
// (not the dual) basis. A block is 223 data bytes followed by 32 parity bytes, the first byte being the highest power.
#pragma once
#include <cstdint>

namespace dect2 {
namespace ssdv {

constexpr int kRsData = 223, kRsParity = 32, kRsBlock = 255;

void rsParity(const uint8_t* data, uint8_t* parity);   // parity of kRsData bytes
int rsCorrect(uint8_t* block);                         // corrects in place; the number of bytes changed, -1 when beyond repair (block untouched)

} // namespace ssdv
} // namespace dect2
