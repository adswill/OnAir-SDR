// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The packet cutter and the bit rate of the RTL-SDR's own TV receiver (dect2/source/ts_align.h)
#include "dect2/source/ts_align.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// packet i: sync byte, its number, and a payload full of false sync bytes
static std::vector<uint8_t> packets(int first, int n) {
    std::vector<uint8_t> v;
    for (int i = first; i < first + n; i++) {
        std::vector<uint8_t> p(188, 0x47);
        p[1] = (uint8_t)i;
        for (int k = 4; k < 188; k++) if ((k * 7 + i) % 5) p[(size_t)k] = (uint8_t)(k ^ i);
        v.insert(v.end(), p.begin(), p.end());
    }
    return v;
}

int main() {
    {   // any piece size, whole packets in order, nothing lost
        for (size_t piece : {1u, 7u, 188u, 512u, 24064u}) {
            const auto in = packets(0, 100);
            TsAligner a;
            std::vector<uint8_t> out;
            for (size_t o = 0; o < in.size(); o += piece) {
                a.feed(in.data() + o, std::min(piece, in.size() - o));
                out.insert(out.end(), a.packets().begin(), a.packets().end());
                a.clearPackets();
            }
            CHECK(out == in, "pieces of %zu bytes: %zu of %zu bytes came out", piece, out.size(), in.size());
        }
    }
    {   // a start in the middle of a packet
        const auto in = packets(0, 20);
        TsAligner a;
        a.feed(in.data() + 100, in.size() - 100);
        CHECK(a.packets().size() == 19 * 188 && a.packets()[1] == 1, "start inside a packet: %zu packets, first %d", a.packets().size() / 188, a.packets().empty() ? -1 : a.packets()[1]);
    }
    {   // 60 bytes lost on the way: the damaged packet goes, the ones after it are found again
        auto in = packets(0, 40);
        in.erase(in.begin() + 10 * 188 + 50, in.begin() + 10 * 188 + 110);
        TsAligner a;
        a.feed(in.data(), in.size());
        const auto& p = a.packets();
        CHECK(a.resyncs() >= 1 && p.size() >= 38 * 188 && p[p.size() - 187] == 39, "after a gap: %zu packets, %d searches", p.size() / 188, (int)a.resyncs());
    }
    {   // noise gives no packets
        std::vector<uint8_t> n(20000);
        uint32_t r = 1;
        for (auto& b : n) { r = r * 1664525u + 1013904223u; b = (uint8_t)(r >> 24); }
        TsAligner a;
        a.feed(n.data(), n.size());
        CHECK(a.packets().size() / 188 <= 2, "noise: %zu packets", a.packets().size() / 188);
    }
    // EN 300 744 table 17 (8 MHz), Mbit/s
    CHECK(std::fabs(tvBitRate(8e6, 2, 1, 3) / 1e6 - 19.91) < 0.01, "64QAM 2/3 1/4: %.3f", tvBitRate(8e6, 2, 1, 3) / 1e6);
    CHECK(std::fabs(tvBitRate(8e6, 0, 0, 3) / 1e6 - 4.98) < 0.01, "QPSK 1/2 1/4: %.3f", tvBitRate(8e6, 0, 0, 3) / 1e6);
    CHECK(std::fabs(tvBitRate(8e6, 2, 4, 0) / 1e6 - 31.67) < 0.01, "64QAM 7/8 1/32: %.3f", tvBitRate(8e6, 2, 4, 0) / 1e6);
    CHECK(tvBitRate(8e6, 3, 0, 0) == 0, "a constellation that does not exist");
    printf(fails ? "%d checks failed\n" : "all checks passed\n", fails);
    return fails != 0;
}
