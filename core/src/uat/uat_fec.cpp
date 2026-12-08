// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The three UAT Reed-Solomon codes (uat_fec.h) on the general codec of modebuilder.h.
#include "dect2/uat/uat_fec.h"
#include "dect2/uat/uat_frame.h"
#include "dect2/modebuilder/modebuilder.h"
#include <algorithm>
#include <cstring>
#include <vector>

namespace {

using Rs = dect2::modebuilder::ReedSolomon;

struct Codes {
    Rs shortFrame{8, 0x187, UAT_SHORT_FRAME_BYTES, UAT_SHORT_FRAME_DATA_BYTES, 120, 1};
    Rs longFrame{8, 0x187, UAT_LONG_FRAME_BYTES, UAT_LONG_FRAME_DATA_BYTES, 120, 1};
    Rs uplink{8, 0x187, UAT_UPLINK_BLOCK_BYTES, UAT_UPLINK_BLOCK_DATA_BYTES, 120, 1};
};

const Codes& codes() {
    static const Codes c;
    return c;
}

// Decodes n bytes into out; returns the bytes corrected or -1.
int decode(const Rs& rs, const uint8_t* in, int n, const int* eras, int nEras, uint8_t* out) {
    std::vector<int> cw(in, in + n);
    const std::vector<int> e = nEras > 0 ? std::vector<int>(eras, eras + nEras) : std::vector<int>();
    const int fixed = rs.decode(cw, e);
    if (fixed >= 0) std::copy(cw.begin(), cw.end(), out);
    return fixed;
}

} // namespace

void init_fec() { codes(); }

int uat_fec_parity(const uint8_t* data, int dataBytes, uint8_t* parity) {
    const Codes& c = codes();
    const Rs* rs = dataBytes == UAT_SHORT_FRAME_DATA_BYTES   ? &c.shortFrame
                 : dataBytes == UAT_LONG_FRAME_DATA_BYTES    ? &c.longFrame
                 : dataBytes == UAT_UPLINK_BLOCK_DATA_BYTES ? &c.uplink
                                                             : nullptr;
    if (!rs) return 0;
    const std::vector<int> cw = rs->encode(std::vector<int>(data, data + dataBytes));
    std::copy(cw.begin() + dataBytes, cw.end(), parity);
    return (int)cw.size() - dataBytes;
}

int correct_adsb_frame_eras(uint8_t* to, const int* erasLong, int nLong, const int* erasShort, int nShort, int* rs_errors) {
    uint8_t word[UAT_LONG_FRAME_BYTES];
    // the payload type is the top five bits of the first byte
    int fixed = decode(codes().longFrame, to, UAT_LONG_FRAME_BYTES, erasLong, nLong, word);
    if (fixed >= 0 && (word[0] >> 3) != 0) {
        std::memcpy(to, word, UAT_LONG_FRAME_BYTES);
        if (rs_errors) *rs_errors = fixed;
        return 2;
    }
    fixed = decode(codes().shortFrame, to, UAT_SHORT_FRAME_BYTES, erasShort, nShort, word);
    if (fixed >= 0 && (word[0] >> 3) == 0) {
        std::memcpy(to, word, UAT_SHORT_FRAME_BYTES);
        if (rs_errors) *rs_errors = fixed;
        return 1;
    }
    if (rs_errors) *rs_errors = 9999;
    return -1;
}

int correct_adsb_frame(uint8_t* to, int* rs_errors) { return correct_adsb_frame_eras(to, nullptr, 0, nullptr, 0, rs_errors); }

int correct_uplink_block_eras(uint8_t* block, const int* eras, int n) {
    return decode(codes().uplink, block, UAT_UPLINK_BLOCK_BYTES, eras, n, block);
}
