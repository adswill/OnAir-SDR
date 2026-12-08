// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Parsers for three type 0 FIGs that only EN 300 401 V1.4.1 describes: FM announcement support (0/27, clause 8.1.11.2.1), FM announcement
// switching (0/28, clause 8.1.11.2.2) and FIC re-direction (0/31, clause 8.1.12). Each takes the whole FIG data field, so the byte holding the
// extension is f[0] and the payload starts at f[1]. Only complete records are returned.
#pragma once
#include "dab_tel.h"
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace dect2 {

// One record per service: SId (16 bits), Rfu (4), number of PI codes (4), then that many 16-bit PI codes. A count of 0 gives an empty list.
inline std::vector<std::pair<uint32_t, DabFmSupport>> parseFmSupport(const uint8_t* f, size_t n) {
    std::vector<std::pair<uint32_t, DabFmSupport>> out;
    for (size_t at = 1; at + 3 <= n;) {
        const uint32_t sid = (uint32_t)f[at] << 8 | f[at + 1];
        const size_t count = f[at + 2] & 0x0F;
        at += 3;
        if (at + 2 * count > n) break;
        DabFmSupport s;
        for (size_t i = 0; i < count; i++, at += 2) s.pi.push_back(f[at] << 8 | f[at + 1]);
        out.emplace_back(sid, std::move(s));
    }
    return out;
}

// Four bytes per record: cluster Id (8 bits), new flag (1), Rfa (1), lower part of the region Id (6), PI code (16)
inline std::vector<DabFmSwitch> parseFmSwitch(const uint8_t* f, size_t n) {
    std::vector<DabFmSwitch> out;
    for (size_t at = 1; at + 4 <= n; at += 4) {
        DabFmSwitch w;
        w.cluster = f[at];
        w.newFlag = (f[at + 1] & 0x80) != 0;
        w.region = f[at + 1] & 0x3F;
        w.pi = f[at + 2] << 8 | f[at + 3];
        out.push_back(w);
    }
    return out;
}

// The payload is 32 flags for the type 0 extensions, then 8 each for types 1 and 2, most significant bit first. Any other length is rejected
// and leaves `out` untouched.
inline bool parseFicRedirect(const uint8_t* f, size_t n, DabFicRedirect& out) {
    if (n != 7) return false;
    out.type0 = (uint32_t)f[1] << 24 | (uint32_t)f[2] << 16 | (uint32_t)f[3] << 8 | f[4];
    out.type1 = f[5];
    out.type2 = f[6];
    return true;
}

} // namespace dect2
