// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Program service data (NRSC reference document 1028s): an ID3 version 2.3 tag (id3.org) carried as an AAS packet.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 { namespace hdr {

// Empty strings leave their frame out.
std::vector<uint8_t> id3Tag(const std::string& title, const std::string& artist, const std::string& album, const std::string& genre);

struct PsdTag {
    std::string title, artist, album, genre, comment, ufid;                // UTF-8
    std::string comPrice, comSeller, comDesc, comUrl, comValid;           // commercial frame (COMR)
};
bool parseId3(const uint8_t* p, size_t n, PsdTag& out);   // false when there is no version 2.3 tag here

}} // namespace dect2::hdr
