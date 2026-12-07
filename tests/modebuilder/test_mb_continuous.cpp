// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A broadcast Mode Builder signal: the carrier stays on and the frames follow back to back, with no silence before the first one.
// The receiver must decode from the start to the end (the squelch used to close after about 14000 symbols, and never opened at all
// for a carrier that was on at sample 0).
#include "dect2/modebuilder/modebuilder.h"
#include <cstdio>
#include <string>

using namespace dect2::modebuilder;

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

int main() {
    const std::string j = R"({"onair_mode":1,"name":"broadcast","sample_rate":76800,"modulation":{"type":"FSK","symbol_rate":9600},"sync":{"word":"0x2DD4","bits":16},"frame":{"length":{"mode":"fixed","bytes":16}},"crc":{"preset":"CRC-16/CCITT-FALSE"},"cycle":{"symbols":400,"flywheel_misses":3}})";
    ParseResult r = parseDefinition(j);
    CHECK(r.ok);
    if (!r.ok) return 1;
    const Definition& d = r.def;
    const int nFrames = 120;   // 48000 symbols
    uint32_t rng = 5;
    std::vector<std::vector<uint8_t>> frames;
    for (int i = 0; i < nFrames; i++) frames.push_back(randomFrame(d, rng));
    GenOptions g;
    g.snrDb = 20;
    g.seed = 4;
    g.noLeadIn = true;
    const std::vector<cf> iq = generate(d, frames, g);
    const double sps = d.sampleRate / d.symbolRate;
    CHECK(iq.size() > (size_t)(40000 * sps));
    const std::vector<Frame> out = decodeIq(d, iq, d.sampleRate);
    int good = 0, late = 0;
    for (const Frame& f : out) {
        if (!f.good()) continue;
        good++;
        if (f.timeSec * d.symbolRate > 30000) late++;
    }
    printf("decoded %d of %d, %d after symbol 30000\n", good, nFrames, late);
    CHECK(good >= nFrames * 9 / 10);
    CHECK(late > 0);
    printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
