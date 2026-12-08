// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Payload: a 3-byte block reference (element identifier 1 bit, south 1, scale 2, block number 20), then either
// run-length bytes (run - 1 in the upper 5 bits, intensity in the lower 3) for the 128 bins of that block, or a bitmap
// naming further blocks that hold no echo. Blocks are 4' of latitude by 48' of longitude, 450 to a ring, numbered from
// the equator and the prime meridian; from 60 degrees on they are twice as wide and only even numbers are used.
#include "dect2/uat/uat_radar.h"

namespace dect2 {
namespace {

constexpr uint32_t kRing = 450, kWideFrom = 405000;

UatNexradBlock place(uint16_t productId, uint32_t num, int scale, bool south) {
    UatNexradBlock b;
    const bool wide = num >= kWideFrom;
    if (wide) num &= ~1u;
    const int factor = scale == 1 ? 5 : scale == 2 ? 9 : 1;
    const uint32_t row = num / kRing, col = num % kRing;
    b.productId = productId;
    b.blockNum = num;
    b.scale = scale;
    b.south = south;
    b.latSize = factor * 4 / 60.0;
    b.lonSize = factor * (wide ? 96 : 48) / 60.0;
    b.latNorth = south ? -(row * 4.0) / 60.0 : (row * 4.0 + factor * 4) / 60.0;
    b.lonWest = col * 0.8;
    return b;
}

} // namespace

bool uatNexradDecode(uint16_t productId, const uint8_t* d, size_t len, std::vector<UatNexradBlock>& out) {
    if ((productId != 63 && productId != 64) || !d || len < 4) return false;
    const bool rle = (d[0] & 0x80) != 0, south = (d[0] & 0x40) != 0;
    const int scale = (d[0] >> 4) & 3;
    const uint32_t num = (uint32_t)(d[0] & 0x0F) << 16 | (uint32_t)d[1] << 8 | d[2];
    if (scale == 3) return false;

    if (rle) {
        UatNexradBlock b = place(productId, num, scale, south);
        size_t n = 0;
        for (size_t i = 3; i < len; i++) {
            const size_t run = (size_t)(d[i] >> 3) + 1;
            if (n + run > b.bins.size()) return false;
            for (size_t k = 0; k < run; k++) b.bins[n++] = d[i] & 7;
        }
        if (n != b.bins.size()) return false;
        out.push_back(b);
        return true;
    }

    // Empty blocks: the referenced one, then four bits in byte 4 (upper nibble) and 8 per extra byte; the lower nibble
    // of byte 4 counts the extra bytes. Offsets stay in the referenced ring.
    const size_t extra = d[3] & 0x0F;
    if (len < 4 + extra) return false;
    const uint32_t step = num >= kWideFrom ? 2 : 1;
    auto add = [&](uint32_t offset) {
        const uint32_t row = num / kRing, col = (num % kRing + offset * step) % kRing;
        UatNexradBlock b = place(productId, row * kRing + col, scale, south);
        b.bins.fill(1);   // received, no echo
        out.push_back(b);
    };
    add(0);
    for (uint32_t bit = 0; bit < 4; bit++)
        if (d[3] & (0x10u << bit)) add(bit + 1);
    for (size_t i = 0; i < extra; i++)
        for (uint32_t bit = 0; bit < 8; bit++)
            if (d[4 + i] & (1u << bit)) add((uint32_t)(5 + 8 * i + bit));
    return true;
}

void uatNexradEncodeRle(const UatNexradBlock& b, int scale, bool south, std::vector<uint8_t>& out) {
    out.push_back((uint8_t)(0x80 | (south ? 0x40 : 0) | (scale & 3) << 4 | ((b.blockNum >> 16) & 0x0F)));
    out.push_back((uint8_t)(b.blockNum >> 8));
    out.push_back((uint8_t)b.blockNum);
    for (size_t i = 0; i < b.bins.size();) {
        size_t run = 1;
        while (run < 32 && i + run < b.bins.size() && b.bins[i + run] == b.bins[i]) run++;
        out.push_back((uint8_t)((run - 1) << 3 | (b.bins[i] & 7)));
        i += run;
    }
}

} // namespace dect2
