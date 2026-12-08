// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Program service data (NRSC reference document 1028s): an ID3 version 2.3 tag (id3.org) carried as an AAS packet.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 { namespace hdr {

// Empty strings leave their frame out. xhdrLot >= 0 adds an XHDR frame linking the object of content type xhdrMime with that
// file identifier; a negative one leaves the frame out.
std::vector<uint8_t> id3Tag(const std::string& title, const std::string& artist, const std::string& album, const std::string& genre,
                            int xhdrLot, uint32_t xhdrMime);

struct PsdTag {
    std::string title, artist, album, genre, comment, ufid;                // UTF-8
    std::string comPrice, comSeller, comDesc, comUrl, comValid;           // commercial frame (COMR)
    // XHDR, the link to a picture. xhdrLot >= 0: show that file; xhdrDrop: this item has no picture; neither: keep the earlier link.
    uint32_t xhdrMime = 0;            // content type code, 0 when the tag has no XHDR frame
    int xhdrLot = -1;
    bool xhdrDrop = false;
};
// false when there is no version 2.3 tag without header flags here, or its declared size runs past n
bool parseId3(const uint8_t* p, size_t n, PsdTag& out);

}} // namespace dect2::hdr
