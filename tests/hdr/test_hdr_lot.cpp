// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio LOT files: an announced size above the 1 MB limit is refused (not truncated and flagged complete), and a file below
// the limit survives a repeated header. Fragments of 4096 bytes are fed straight to the file layer.
#include <cstdint>
#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <functional>
#include <cstring>
#define private public
#include "dect2/hdr/hdr_l2.h"
#undef private
#include "../common/test_util.h"
using namespace dect2::hdr;

static std::vector<uint8_t> frag(int lot, uint32_t seq, uint32_t fileSize, const std::vector<uint8_t>& body, bool header) {
    const std::string name = "art.png";
    std::vector<uint8_t> p;
    p.push_back((uint8_t)(8 + (header ? 16 + name.size() : 0)));
    p.push_back(0);
    p.push_back((uint8_t)lot); p.push_back((uint8_t)(lot >> 8));
    for (int i = 0; i < 4; i++) p.push_back((uint8_t)(seq >> (8 * i)));
    if (header) {
        for (int i = 0; i < 4; i++) p.push_back(i == 0);          // version 1
        for (int i = 0; i < 4; i++) p.push_back(0);               // expiry
        for (int i = 0; i < 4; i++) p.push_back((uint8_t)(fileSize >> (8 * i)));
        for (int i = 0; i < 4; i++) p.push_back(0);               // mime
        p.insert(p.end(), name.begin(), name.end());
    }
    p.insert(p.end(), body.begin(), body.end());
    return p;
}

static void feed(L2Decoder& d, int port, int lot, uint32_t fileSize, bool repeatHeader) {
    const std::vector<uint8_t> body(4096, 0x5A);
    const uint32_t nf = (fileSize + 4095) / 4096;
    for (uint32_t i = 0; i < nf; i++) {
        auto f = frag(lot, i, fileSize, body, i == 0);
        d.lot(port, f.data(), f.size());
        if (repeatHeader && i == nf / 2) { auto h = frag(lot, 0, fileSize, body, true); d.lot(port, h.data(), h.size()); }
    }
}

int main() {
    std::vector<uint8_t> out;
    {
        L2Decoder d;
        feed(d, 0x1234, 5, (1u << 20) + 4096 * 40, false);   // 1.16 MB announced
        CHECK(!d.lotBytes(0x1234, 5, out), "an oversize file must not complete as a truncated object");
    }
    {
        L2Decoder d;
        feed(d, 0x1234, 6, 600 * 1024, true);                 // header repeated in the middle
        CHECK(d.lotBytes(0x1234, 6, out) && out.size() == 600 * 1024, "a file below the limit still completes (%zu bytes)", out.size());
    }
    return testSummary("hdr_lot");
}
