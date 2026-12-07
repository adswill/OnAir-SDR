// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The side information of a DRM AAC frame, checked without OnAir's own encoder. DRM sends AAC with virtual codebooks (VCB11): a section of codebook 11
// or 16 to 31 is one band wide and carries no section length (ISO/IEC 14496-3, section_data). Decoder and test encoder once both read and wrote a length
// there, so every loopback passed while a real station that used codebook 11 lost every audio frame. The frame here is written bit by bit.
#include "../../core/src/drm/drm_aac_internal.h"
#include "dect2/drm/drm_msg.h"
#include "../data/drm/real_aac.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace dect2;
#include "../common/test_util.h"

namespace {
struct Bits {
    std::vector<uint8_t> b;   // one bit each
    void put(uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) b.push_back((uint8_t)((v >> i) & 1)); }
    std::vector<uint8_t> bytes() const {
        std::vector<uint8_t> o((b.size() + 7) / 8, 0);
        for (size_t i = 0; i < b.size(); i++) o[i >> 3] |= (uint8_t)(b[i] << (7 - (i & 7)));
        return o;
    }
};

// CRC-8 of clause 5.4: x^8 + x^4 + x^3 + x^2 + 1, all ones at the start, inverted at the end
uint8_t crcBits(const std::vector<uint8_t>& bits) {
    uint8_t r = 0xFF;
    for (uint8_t bit : bits) {
        const int top = ((r >> 7) ^ bit) & 1;
        r = (uint8_t)(r << 1);
        if (top) r ^= 0x1D;
    }
    return (uint8_t)~r;
}

// a mono 12 kHz frame of two bands in codebook `cb`, all spectral values zero
void virtualCodebookFrame(int cb) {
    Bits s;
    s.put(0, 1); s.put(0, 2); s.put(0, 1);   // reserved bit, long window, sine shape
    s.put(2, 6);                             // max_sfb
    s.put(0, 1); s.put(0, 1);                // no TNS, no pulses
    s.put(100, 8);                           // global_gain
    s.put((uint32_t)cb, 5);                  // band 0: no length follows
    s.put((uint32_t)cb, 5);                  // band 1
    s.put(0, 1); s.put(0, 1);                // two scale factor differences of 0 (the one bit code)
    s.put(32, 14); s.put(4, 6);              // 32 bits of spectral data, longest code word 4
    const uint8_t crc = crcBits(s.b);        // covers the side information (there is no TNS data)
    s.put(0, 32);                            // each band is 8 lines: eight code words of codebook 11 for the pair (0, 0), 0000 each
    while (s.b.size() < 96) s.put(0, 1);
    const std::vector<uint8_t> d = s.bytes();
    int status = -1;
    const std::vector<uint8_t> raw = drm::aac::frameToRaw(d.data(), (int)d.size(), crc, 12000, false, status);
    CHECK(status == 0 && !raw.empty(), "codebook %d frame: status %d, %zu bytes", cb, status, raw.size());
}

std::vector<uint8_t> fromHex(const char* h) {
    std::vector<uint8_t> o;
    int nib = -1;
    for (; *h; h++) {
        const char c = *h;
        const int v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
        if (v < 0) continue;
        if (nib < 0) nib = v;
        else { o.push_back((uint8_t)(nib * 16 + v)); nib = -1; }
    }
    return o;
}

// real over-the-air audio super frames: every audio frame must pass its CRC and decode
void realSuperFrame(const char* what, const char* hex, int rateHz) {
    const std::vector<uint8_t> d = fromHex(hex);
    const int n = drm::aacNumFrames(false, rateHz);
    drm::AacSuperFrame sf;
    const bool parsed = drm::aacSuperFrameParse(d.data(), (int)d.size(), 0, n, sf);
    CHECK(parsed, "%s: super frame of %zu bytes", what, d.size());
    if (!parsed) return;
    int good = 0;
    for (int i = 0; i < n; i++) {
        int status = -1;
        drm::aac::frameToRaw(sf.frames[(size_t)i].data(), (int)sf.frames[(size_t)i].size(), sf.crc[(size_t)i], rateHz, false, status);
        good += status == 0 ? 1 : 0;
    }
    CHECK(good == n, "%s: %d of %d audio frames", what, good, n);
}
}  // namespace

int main() {
    for (int cb : {11, 16, 31}) virtualCodebookFrame(cb);
    realSuperFrame("Deutsche Welle 0", kRealAacDw0, 24000);
    realSuperFrame("Deutsche Welle 1", kRealAacDw1, 24000);
    realSuperFrame("Radio Netherlands 0", kRealAacRnw0, 12000);
    realSuperFrame("Radio Netherlands 1", kRealAacRnw1, 12000);
    return testSummary("drm_aacsect");
}
