// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The annex tables and the pseudo random sequences of GY/T 220.1-2006.
#include "dect2/cmmb/cmmb_defs.h"   // annexes C and D
#include "dect2/cmmb2/layout.h"
#include "dect2/cmmb2/tables.h"
#include <cstdio>
#include <set>
#include <vector>
using namespace dect2::cmmb2;
#include "../common/test_util.h"

int main() {
    for (LdpcRate rate : {LdpcRate::Half, LdpcRate::ThreeQuarters}) {
        const bool half = rate == LdpcRate::Half;
        const uint16_t* order = half ? dect2::cmmb::kColOrderHalf : dect2::cmmb::kColOrderThreeQuarters;
        const uint16_t* h = dect2::cmmb::ldpcCheckRow(half ? dect2::cmmb::LdpcRate::Half : dect2::cmmb::LdpcRate::ThreeQuarters, 0);
        const int rows = ldpcParityBits(rate), w = ldpcRowWeight(rate);
        std::vector<int> seen(kLdpcN, 0), weight(kLdpcN, 0);
        for (int i = 0; i < kLdpcN; ++i)
            if (order[i] < kLdpcN) seen[order[i]]++;
        CHECK(seen == std::vector<int>(kLdpcN, 1), "annex C is not a permutation");
        bool ascending = true;
        for (int r = 0; r < rows; ++r)
            for (int j = 0; j < w; ++j) {
                const int c = h[r * w + j];
                ascending = ascending && c < kLdpcN && (!j || c > h[r * w + j - 1]);
                if (c < kLdpcN) weight[c]++;
            }
        CHECK(ascending, "annex D: %d distinct columns per row", w);
        CHECK(weight == std::vector<int>(kLdpcN, 3), "annex D: column weight 3");
    }
    const uint16_t* firstRow = dect2::cmmb::ldpcCheckRow(dect2::cmmb::LdpcRate::Half, 0);
    CHECK(firstRow[0] == 0 && firstRow[5] == 30 && dect2::cmmb::ldpcCheckRow(dect2::cmmb::LdpcRate::Half, 2304)[0] == 4608, "annex D rows 0 and 2304");
    CHECK(dect2::cmmb::kColOrderHalf[6] == 9 && dect2::cmmb::kColOrderHalf[9215] == 9215, "annex C ends");

    for (Bandwidth b : {Bandwidth::Mhz8, Bandwidth::Mhz2}) {
        std::set<std::vector<uint8_t>> ids;
        for (int i = 0; i < kTxIdCount; ++i) {
            const auto s = txIdSequence(b, i);
            CHECK((int)s.size() == numerology(b).txIdBits, "TxID length");
            ids.insert(s);
        }
        CHECK(ids.size() == 256, "TxID sequences differ: %zu", ids.size());
    }
    // sequence 0 at 2 MHz is 05B1D0D73D: its 37 bits start 0 0 1 0 1 1 0 1
    const auto id = txIdSequence(Bandwidth::Mhz2, 0);
    CHECK((std::vector<uint8_t>(id.begin(), id.begin() + 8) == std::vector<uint8_t>{0, 0, 1, 0, 1, 1, 0, 1}), "TxID bit order");

    const auto pn = syncPn(Bandwidth::Mhz8);
    CHECK(pn.size() == 1536 && syncPn(Bandwidth::Mhz2).size() == 314, "PN lengths");
    const int start[11] = {0, 1, 1, 1, 0, 1, 0, 1, 1, 0, 1};
    for (int i = 0; i < 11; ++i) CHECK(pn[i] == start[i], "PN initial value, bit %d", i);
    for (int i = 0; i + 11 < 1536; ++i) CHECK(pn[i + 11] == (pn[i] ^ pn[i + 2]), "PN recurrence at %d", i);

    CHECK(scramblerSeed(0) == 1 && scramblerSeed(4) == 0x744 && scramblerSeed(2) == scramblerSeed(5) && scramblerSeed(3) == scramblerSeed(7), "table 8");
    const auto p = scramblerSequence(Bandwidth::Mhz8, 0);
    CHECK(p.size() == 53u * 3076u, "scrambler length");
    std::vector<int> si(p.size()), sq(p.size());
    for (size_t i = 0; i < p.size(); ++i) {
        si[i] = p[i].real() < 0;
        sq[i] = p[i].imag() < 0;
    }
    for (int i = 0; i < 12; ++i) CHECK(si[i] == (i == 11), "S_i starts with the seed, bit %d", i);
    for (size_t i = 0; i + 12 < 9000; ++i) CHECK(si[i + 12] == (si[i] ^ si[i + 1] ^ si[i + 4] ^ si[i + 6]), "scrambler recurrence at %zu", i);
    for (size_t i = 0; i < 9000; ++i) CHECK(sq[i] == si[i + 3], "S_q is stage 3 at %zu", i);
    size_t period = 1;
    while (period < 5000) {
        size_t i = 0;
        while (i < 12 && si[period + i] == si[i]) ++i;
        if (i == 12) break;
        ++period;
    }
    CHECK(period == 4095, "scrambler period %zu", period);
    return testSummary("cmmb2 tables");
}
