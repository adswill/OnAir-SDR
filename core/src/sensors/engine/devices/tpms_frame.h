// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Framing shared by the tyre pressure decoders: sync search, line decoding and record start.
#pragma once
#include "../decoders.h"
#include "dect2/sensors/subghz_check.h"

namespace dect2::subghz::tpms {

using Bytes = std::vector<uint8_t>;

inline std::string hexNumber(uint32_t v, int digits, bool upper = false) {
    const char* d = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    std::string s((size_t)digits, '0');
    for (int i = digits - 1; i >= 0; i--, v >>= 4) s[(size_t)i] = d[v & 15];
    return s;
}

inline std::string hexBytes(const Bytes& b, size_t from, size_t n) {
    std::string s;
    for (size_t i = from; i < from + n; i++) s += hexNumber(b[i], 2);
    return s;
}

// `count` bits from `pos` as a number, MSB first (count <= 32)
inline uint32_t field(const Row& r, unsigned pos, unsigned count) {
    uint32_t v = 0;
    for (unsigned i = 0; i < count; i++) v = v << 1 | (uint32_t)r.bit(pos + i);
    return v;
}

inline uint32_t be32(const Bytes& b, size_t at) {
    return (uint32_t)b[at] << 24 | (uint32_t)b[at + 1] << 16 | (uint32_t)b[at + 2] << 8 | b[at + 3];
}

inline Record rec(const char* model) {
    Record r;
    r.add("model", model).add("type", "TPMS");
    return r;
}

inline int one(const RecordSink& sink, const Record& r) {
    sink(r);
    return 1;
}

// Calls take(row, position) at every match of the sync in every row, inverted first when asked. take returns 1 or a Reject.
template <class Take>
int eachSync(const BitRows& rows, uint32_t sync, unsigned syncBits, bool invert, Take take) {
    Row pattern;
    pattern.pushBits(sync, syncBits);
    int n = 0, why = kRejectNotMine;
    for (unsigned i = 0; i < rows.size(); i++) {
        Row r = rows[i];
        if (invert) r.invert();
        for (unsigned p = r.find(pattern); p < r.size(); p = r.find(pattern, p + 1)) {
            const int got = take(static_cast<const Row&>(r), p);
            if (got > 0) n += got;
            else why = got;
        }
    }
    return n ? n : why;
}

// Manchester or differential Manchester from `from`; false when fewer than `bits` come out
inline bool manchester(const Row& r, unsigned from, unsigned bits, Row& out) {
    r.manchesterDecode(from, out, bits);
    return out.size() >= bits;
}
inline bool diffManchester(const Row& r, unsigned from, unsigned bits, Row& out) {
    r.diffManchesterDecode(from, out, bits);
    return out.size() >= bits;
}

}  // namespace dect2::subghz::tpms
