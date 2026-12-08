// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DAB FM announcement support and switching (FIG 0/27, 0/28) and FIC re-direction (FIG 0/31), read from the FIG data field: f[0] is the FIG
// header byte (the extension), the records follow it. The layouts are those of EN 300 401 V1.4.1 clauses
// 8.1.11.2.1, 8.1.11.2.2 and 8.1.12. A record cut short by the end of the field is dropped whole.
#pragma once
#include "dab_tel.h"
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace dect2 {

// FIG 0/27: repeated records of SId (16 bits), one byte (4 bits Rfu, 4 bits number of PI codes N), N PI codes (16 bits each)
inline std::vector<std::pair<uint32_t, DabFmSupport>> parseFmSupport(const uint8_t* f, size_t n) {
    // to be written
}

// FIG 0/28: repeated records of cluster Id (8 bits), new flag (1), Rfa (1), region Id (6), PI code (16)
inline std::vector<DabFmSwitch> parseFmSwitch(const uint8_t* f, size_t n) {
    // to be written
}

// FIG 0/31: the header byte and six flag bytes, so exactly 7 bytes. False for any other length.
inline bool parseFicRedirect(const uint8_t* f, size_t n, DabFicRedirect& out) {
    // to be written
}

} // namespace dect2
