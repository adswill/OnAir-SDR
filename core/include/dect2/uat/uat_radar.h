// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FIS-B NEXRAD (products 63 regional, 64 CONUS) in the global block representation of DO-358.
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {

struct UatNexradBlock {
    uint16_t productId = 0;
    uint32_t blockNum = 0;
    int scale = 0;                       // 0 full resolution, 1 five times, 2 nine times coarser
    bool south = false;
    double latNorth = 0, lonWest = 0;    // degrees: north edge, west edge (0..360 east)
    double latSize = 0, lonSize = 0;     // degrees
    std::array<uint8_t, 128> bins{};     // 4 rows of 32, north to south, west to east; intensity 0..7
};

// Appends the blocks of one product payload. False (nothing appended) for another product or a malformed payload.
bool uatNexradDecode(uint16_t productId, const uint8_t* data, size_t len, std::vector<UatNexradBlock>& out);

// Appends a run-length coded payload for `b` (for generated test data).
void uatNexradEncodeRle(const UatNexradBlock& b, int scale, bool south, std::vector<uint8_t>& out);

} // namespace dect2
