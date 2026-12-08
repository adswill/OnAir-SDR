// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_sig.h"
#include <algorithm>

namespace dect2 { namespace hdr {
namespace {

// A service record is a marker (0x4x), a 16-bit number and a spare byte. A tagged record (0x6x) is a marker, a length
// that counts itself and the content, and the content. Numbers are least significant byte first.
constexpr uint8_t kAudioService = 0x40, kDataService = 0x41, kAudioComp = 0x66, kDataComp = 0x67, kName = 0x69;
constexpr size_t kAudioCompContent = 11, kDataCompContent = 12, kMaxName = 253;

void le(std::vector<uint8_t>& out, uint32_t v, int bytes) {
    for (int i = 0; i < bytes; i++) out.push_back((uint8_t)(v >> (8 * i)));
}
uint32_t le(const uint8_t* p, int bytes) {
    uint32_t v = 0;
    for (int i = 0; i < bytes; i++) v |= (uint32_t)p[i] << (8 * i);
    return v;
}

// names travel as ISO 8859-1; what it cannot hold becomes '?'
std::vector<uint8_t> toLatin1(const std::string& s) {
    std::vector<uint8_t> out;
    for (size_t i = 0; i < s.size() && out.size() < kMaxName;) {
        const uint8_t c = (uint8_t)s[i++];
        uint32_t v = c;
        if (c >= 0xC0) {
            v = c & (c >= 0xF0 ? 0x07 : c >= 0xE0 ? 0x0F : 0x1F);
            while (i < s.size() && ((uint8_t)s[i] & 0xC0) == 0x80) v = v << 6 | ((uint8_t)s[i++] & 0x3F);
        }
        out.push_back(v <= 0xFF ? (uint8_t)v : '?');
    }
    return out;
}

std::string fromLatin1(const uint8_t* p, size_t n) {
    std::string s;
    for (size_t i = 0; i < n; i++) {
        if (p[i] < 0x80) s += (char)p[i];
        else { s += (char)(0xC0 | p[i] >> 6); s += (char)(0x80 | (p[i] & 0x3F)); }
    }
    return s;
}

} // namespace

std::vector<uint8_t> sigTable(const std::vector<SigService>& services) {
    std::vector<uint8_t> out;
    for (const SigService& s : services) {
        out.push_back(s.audio ? kAudioService : kDataService);
        le(out, (uint32_t)s.number, 2);
        out.push_back(0);
        if (!s.name.empty()) {
            const std::vector<uint8_t> name = toLatin1(s.name);
            out.insert(out.end(), {kName, (uint8_t)(name.size() + 2), 0});
            out.insert(out.end(), name.begin(), name.end());
        }
        for (const SigService::Comp& c : s.comps) {
            out.push_back(c.audio ? kAudioComp : kDataComp);
            out.push_back((uint8_t)((c.audio ? kAudioCompContent : kDataCompContent) + 1));
            out.push_back((uint8_t)c.id);
            if (c.audio) {
                out.insert(out.end(), {(uint8_t)c.port, (uint8_t)c.type});
                le(out, 0, 4);
            } else {
                le(out, (uint32_t)c.port, 2);
                le(out, (uint32_t)c.sdType, 2);
                out.push_back((uint8_t)c.type);
                le(out, 0, 2);
            }
            le(out, c.mime, 4);
        }
    }
    return out;
}

std::vector<SigService> parseSig(const uint8_t* p, size_t n) {
    std::vector<SigService> out;
    for (size_t at = 0; at < n;) {
        const uint8_t marker = p[at];
        if ((marker & 0xF0) == 0x40) {
            if (n - at < 4) break;
            SigService s;
            s.audio = marker == kAudioService;
            s.number = (int)le(p + at + 1, 2);
            out.push_back(s);
            at += 4;
            continue;
        }
        if ((marker & 0xF0) != 0x60 || out.empty() || n - at < 2) break;
        const size_t length = p[at + 1];
        if (length < 1 || length > n - at - 1) break;
        const uint8_t* c = p + at + 2;
        const size_t have = length - 1;
        at += length + 1;
        SigService& s = out.back();
        if (marker == kName && have >= 1)
            s.name = fromLatin1(c + 1, (size_t)(std::find(c + 1, c + have, 0) - (c + 1)));
        else if (marker == kAudioComp && have >= kAudioCompContent)
            s.comps.push_back({true, c[0], c[1], c[2], le(c + 7, 4), -1});
        else if (marker == kDataComp && have >= kDataCompContent)
            s.comps.push_back({false, c[0], (int)le(c + 1, 2), c[5], le(c + 8, 4), (int)le(c + 3, 2)});
    }
    return out;
}

}} // namespace dect2::hdr
