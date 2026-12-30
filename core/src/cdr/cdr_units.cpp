// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/cdr/cdr_units.h"
#include <algorithm>

namespace dect2::cdr {

namespace {

constexpr size_t kHeader = 6;            // bytes needed to read the frame size
constexpr size_t kMinConstUnits = 3;     // a constant unit length needs at least this many whole units as proof
constexpr size_t kMaxExtension = 2048;   // more than this between two frames is damage, not extension bytes

struct Header {
    size_t bytes = 0;                    // frame length, 0: no header here
    int kind = 0;                        // the six bits behind the frame size: they stay the same through a stream
};

Header readHeader(const uint8_t* p, size_t n) {
    Header h;
    if (n < kHeader || p[0] != 0x7F || p[1] != 0xFF) return h;
    const uint32_t v = (uint32_t)p[2] << 24 | (uint32_t)p[3] << 16 | (uint32_t)p[4] << 8 | p[5];
    const bool longForm = v >> 31;
    const size_t words = longForm ? (v >> 17) & 0x1FFF : (v >> 21) & 0x3FF;
    h.bytes = words >= 2 ? words * 4 : 0;
    h.kind = (int)((longForm ? v >> 11 : v >> 15) & 0x3F);
    return h;
}

// The unit length when every unit of the file has the same one, else 0
size_t constantUnit(const std::vector<uint8_t>& b) {
    const Header first = readHeader(b.data(), b.size());
    if (!first.bytes) return 0;
    for (size_t len = first.bytes; len <= b.size() / kMinConstUnits; len++) {
        const size_t units = b.size() / len, tail = units * len;
        bool ok = b.size() - tail < 2 || (b[tail] == 0x7F && b[tail + 1] == 0xFF);
        for (size_t u = 0; u < units && ok; u++) {
            const Header h = readHeader(&b[u * len], len);
            ok = h.bytes && h.bytes <= len && h.kind == first.kind;
        }
        if (!ok) continue;
        // Units of a repeating pattern of lengths also line up at the pattern's length: then most "units" hold a second frame.
        size_t doubled = 0;
        for (size_t u = 0; u < units; u++) {
            const uint8_t* p = &b[u * len];
            for (size_t at = readHeader(p, len).bytes; at + kHeader <= len; at++) {
                const Header h = readHeader(p + at, len - at);
                if (h.bytes && at + h.bytes <= len && h.kind == first.kind) { doubled++; break; }
            }
        }
        if (doubled * 2 <= units) return len;
    }
    return 0;
}

} // namespace

DraFormat draFormat(const uint8_t* p, size_t n) {
    static const int kRates[16] = {8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000, 88200, 96000, 176400, 192000, 0, 0, 0};
    DraFormat f;
    const Header h = readHeader(p, n);
    if (!h.bytes) return f;
    const uint32_t v = (uint32_t)p[2] << 24 | (uint32_t)p[3] << 16 | (uint32_t)p[4] << 8 | p[5];
    f.sampleRate = kRates[h.kind & 15];
    f.channels = (v >> 31) ? (int)((v >> 5) & 0x3F) + 1 + (int)((v >> 3) & 3) : (int)((v >> 12) & 7) + 1 + (int)((v >> 11) & 1);
    return f;
}

size_t draFrameBytes(const uint8_t* p, size_t n) {
    const size_t bytes = readHeader(p, n).bytes;
    return bytes <= n ? bytes : 0;
}

std::vector<std::vector<uint8_t>> splitDraUnits(const std::vector<uint8_t>& b) {
    std::vector<std::vector<uint8_t>> out;
    if (const size_t len = constantUnit(b)) {
        for (size_t at = 0; at + len <= b.size(); at += len) out.emplace_back(b.begin() + (long)at, b.begin() + (long)(at + len));
        return out;
    }
    // Units of different lengths: the longest chain of frames through the file, where each next frame starts at or behind the end of the one
    // before. A false sync word has a random frame size that jumps over real frames, so a chain through it is shorter.
    struct Node { size_t at, bytes; int chain; int next; };   // next: index of the following node (-1: none)
    std::vector<Node> nodes;                                  // from the end of the file to its start
    std::vector<int> best[64];                                // per kind, by falling position: node with the longest chain so far (ties: the nearest)
    std::vector<size_t> bestAt[64];
    int start = -1;
    for (size_t at = b.size() >= kHeader ? b.size() - kHeader + 1 : 0; at-- > 0;) {
        const Header h = readHeader(&b[at], b.size() - at);
        if (!h.bytes) continue;
        Node n{at, h.bytes, 0, -1};
        if (at + h.bytes <= b.size()) {                       // a frame that is cut off stays at 0: it only ends the unit before it
            n.chain = 1;
            const auto& pos = bestAt[h.kind];
            const auto it = std::partition_point(pos.begin(), pos.end(), [&](size_t p) { return p >= at + h.bytes; });
            if (it != pos.begin()) {
                n.next = best[h.kind][(size_t)(it - pos.begin()) - 1];
                n.chain += nodes[(size_t)n.next].chain;
            }
        }
        nodes.push_back(n);
        const int me = (int)nodes.size() - 1;
        const bool longest = best[h.kind].empty() || n.chain >= nodes[(size_t)best[h.kind].back()].chain;
        best[h.kind].push_back(longest ? me : best[h.kind].back());
        bestAt[h.kind].push_back(at);
        if (n.chain > 0 && (start < 0 || n.chain >= nodes[(size_t)start].chain)) start = me;
    }
    for (int i = start; i >= 0 && nodes[(size_t)i].chain > 0; i = nodes[(size_t)i].next) {
        const Node& n = nodes[(size_t)i];
        size_t end = n.next >= 0 ? nodes[(size_t)n.next].at : b.size();
        if (end - n.at - n.bytes > kMaxExtension) end = n.at + n.bytes;
        out.emplace_back(b.begin() + (long)n.at, b.begin() + (long)end);
    }
    return out;
}

} // namespace dect2::cdr
