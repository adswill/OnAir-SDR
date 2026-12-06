// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The ELAD FDM-DUO driver (issue #251) without a radio: the tuning word (pinned to two values read off a real FDM-DUO), the tune request layout,
// the EEPROM number decoding, the sample scale and the unpacking of the 32-bit I/Q stream at every split. NOT tested here: that a radio answers
// the requests (the driver is untested on hardware).
#include "dect2/source/elad.h"
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2::elad;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static void le32(std::vector<uint8_t>& v, int32_t x) { for (int i = 0; i < 4; i++) v.push_back((uint8_t)((uint32_t)x >> (8 * i))); }

int main() {
    // ids: only the FDM-DUO
    CHECK(isDuo(0x1721, 0x061a));
    CHECK(!isDuo(0x1721, 0x061c));   // an FDM-S2 needs a firmware load OnAir does not do
    CHECK(!isDuo(0x1df7, 0x061a));

    // tuning word, against the radio's own read-back (clock corrected by this unit's EEPROM -2678 Hz)
    const double clk = kClockHz - 2678.0;
    CHECK(tuningWord(940000.0, clk) == 0x01F55821u);
    CHECK(tuningWord(991300.0, clk) == 0x0210B471u);
    CHECK(tuningWord(0.0, clk) == 0u);
    CHECK(tuningWord(-5.0, clk) == 0u);              // negative is clamped to zero
    CHECK(tuningWord(clk, clk) == 0u);               // a whole clock wraps to phase zero
    CHECK(tuningWord(clk / 2, clk) == 0x80000000u);
    CHECK(tuningWord(1e6, 0.0) == 0u);               // no clock, no word

    // request layout: word 0x01F55821 -> value 0x5821, index sub 0xF2 | 0xF5, payload [0x01, 0x00]
    const TuneRequest t = tuneRequest(0x01F55821u);
    CHECK(t.value == 0x5821 && t.index == 0xF2F5 && t.data[0] == 0x01 && t.data[1] == 0x00);
    const TuneRequest t2 = tuneRequest(0xFFFFFFFFu);
    CHECK(t2.value == 0xFFFF && t2.index == 0xF2FF && t2.data[0] == 0xFF);
    CHECK(gatewayIndex(kSubFifoInit) == 0xE800 && gatewayIndex(kSubFifoRun) == 0xE900);

    // the start acknowledgement is the run code echoed
    const uint8_t ok[1] = {0xE9}, bad[1] = {0x00};
    CHECK(fifoStartAcked(ok, 1) && !fifoStartAcked(bad, 1) && !fifoStartAcked(ok, 0));

    // EEPROM numbers: little-endian; an unprogrammed (0xFF) float is a NaN and refused
    int32_t i = 0; float f = 0;
    const uint8_t neg[4] = {0x72, 0xF5, 0xFF, 0xFF};   // -2702
    CHECK(eepromI32(neg, 4, i) && i == -2702);
    CHECK(!eepromI32(neg, 3, i));
    const uint8_t one[4] = {0x00, 0x00, 0x80, 0x3F};
    CHECK(eepromF32(one, 4, f) && f == 1.0f);
    const uint8_t blank[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    CHECK(!eepromF32(blank, 4, f));
    CHECK(!eepromF32(one, 2, f));

    // scale: the DUO's fixed 21.4 dB, plus the unit's offset
    CHECK(std::fabs(sampleScale(0.0f) - std::pow(10.0f, 21.4f / 20.0f)) < 1e-3f);
    CHECK(std::fabs(sampleScale(-21.4f) - 1.0f) < 1e-4f);

    // unpacking: full scale maps to +1 / -1 (times the scale), I before Q
    std::vector<uint8_t> w;
    le32(w, INT32_MAX); le32(w, INT32_MIN); le32(w, 0); le32(w, 1 << 30);
    std::vector<std::complex<float>> out;
    Unpacker u;
    u.feed(w.data(), w.size(), out);
    CHECK(out.size() == 2);
    CHECK(std::fabs(out[0].real() - 1.0f) < 1e-6f && std::fabs(out[0].imag() + 1.0f) < 1e-6f);
    CHECK(out[1].real() == 0.0f && std::fabs(out[1].imag() - 0.5f) < 1e-6f);
    u.setScale(0.5f);
    out.clear();
    u.feed(w.data(), 8, out);
    CHECK(out.size() == 1 && std::fabs(out[0].real() - 0.5f) < 1e-6f);

    // every split of the stream (inside a component, between I and Q, between samples) gives the same samples
    for (size_t cut = 0; cut <= w.size(); cut++) {
        Unpacker a;
        a.setScale(1.0f);
        std::vector<std::complex<float>> o;
        a.feed(w.data(), cut, o);
        a.feed(w.data() + cut, w.size() - cut, o);
        CHECK(o.size() == 2);
        if (o.size() == 2) CHECK(std::fabs(o[0].real() - 1.0f) < 1e-6f && std::fabs(o[1].imag() - 0.5f) < 1e-6f);
    }
    // a lone I is held back; reset drops it
    Unpacker h;
    out.clear();
    h.feed(w.data(), 4, out);
    CHECK(out.empty());
    h.reset();
    h.feed(w.data() + 4, 8, out);   // after reset: Q-looking word is now an I, the next is its Q
    CHECK(out.size() == 1);

    if (failures) { printf("%d failure(s)\n", failures); return 1; }
    printf("elad: ok\n");
    return 0;
}
