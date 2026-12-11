// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Parameters and carrier layout against the figures of GY/T 220.1-2006.
#include "dect2/cmmb2/layout.h"
#include <cmath>
#include <cstdio>
#include <set>
#include <utility>
using namespace dect2::cmmb2;
#include "../common/test_util.h"

int main() {
    for (Bandwidth b : {Bandwidth::Mhz8, Bandwidth::Mhz2}) {
        const Numerology& n = numerology(b);
        const bool wide = b == Bandwidth::Mhz8;
        CHECK(n.symbolOffset(kSymbolsPerSlot) == n.slotSamples && n.slotSamples * 40 == n.sampleRate, "slot of 25 ms: %d", n.symbolOffset(kSymbolsPerSlot));
        const auto cont = continualPilots(b);
        CHECK((int)cont.size() == n.continualPilots, "continual pilots %zu", cont.size());
        int data = 0;
        for (int s = 0; s < kSymbolsPerSlot; ++s) {
            const auto d = dataCarriers(b, s);
            const auto sc = scatteredPilots(b, s);
            std::set<int> all(cont.begin(), cont.end());
            all.insert(sc.begin(), sc.end());
            all.insert(d.begin(), d.end());
            CHECK((int)all.size() == n.activeCarriers && (int)(cont.size() + sc.size() + d.size()) == n.activeCarriers && *all.rbegin() == n.activeCarriers - 1, "symbol %d: carriers overlap", s);
            data += (int)d.size();
        }
        CHECK(data == (wide ? 138330 : 27666) && data == n.dataPerSlot && n.usedPerSlot == (wide ? 138240 : 27648), "data carriers %d", data);
        CHECK(n.bitInterleaverRows * n.bitInterleaverCols == n.usedPerSlot, "bit interleaver size");
        CHECK(scatteredPilots(b, 0).front() == 1 && scatteredPilots(b, 1).front() == 5 && scatteredPilots(b, 0).back() == (wide ? 3067 : 619), "scattered pilot positions");

        std::set<int> bins;
        for (int c = 0; c < n.activeCarriers; ++c) bins.insert(carrierBin(b, c));
        CHECK((int)bins.size() == n.activeCarriers && !bins.count(0) && *bins.rbegin() == n.fftSize - 1 && carrierBin(b, n.activeCarriers / 2) == (wide ? 2558 : 710), "carrier bins");
        CHECK(syncBin(b, n.syncPnLen / 2 - 1) == (wide ? 768 : 157) && syncBin(b, n.syncPnLen / 2) == (wide ? 1280 : 355) && syncBin(b, n.syncPnLen - 1) == n.syncFft - 1, "sync bins");
        CHECK(txIdBin(b, n.txIdBits / 2 - 1) == (wide ? 95 : 18) && txIdBin(b, n.txIdBits / 2) == (wide ? 160 : 45) && txIdBin(b, n.txIdBits - 1) == n.txIdFft - 1, "TxID bins");

        const std::set<int> contSet(cont.begin(), cont.end());
        std::set<int> info;
        for (int k = 0; k < 16; ++k)
            for (int c : transmissionInfoCarriers(b, k)) {
                CHECK(contSet.count(c), "indication carrier %d is not a continual pilot", c);
                info.insert(c);
            }
        CHECK((int)info.size() == (wide ? 64 : 16), "indication carriers %zu", info.size());

        for (int m = 0; m < 3; ++m)
            for (int r = 0; r < 2; ++r)
                for (int i = 0; i < 3; ++i) {
                    const auto mod = (Modulation)m;
                    const auto rate = (LdpcRate)r;
                    const auto mode = (InterleaverMode)i;
                    if (!interleaverModeAllowed(b, mod, mode)) continue;
                    const int slots = byteInterleaverSlots(b, mod, rate, mode);
                    CHECK(slots > 0 && slots * ldpcBlocksPerSlot(b, mod) * ldpcInfoBits(rate) == byteInterleaverRows(b, rate, mode) * kRsN * 8, "interleaver %d/%d/%d is not whole slots", m, r, i);
                }
    }
    CHECK(byteInterleaverRows(Bandwidth::Mhz8, LdpcRate::ThreeQuarters, InterleaverMode::Three) == 432 && byteInterleaverRows(Bandwidth::Mhz2, LdpcRate::Half, InterleaverMode::One) == 36, "table 2");
    CHECK(!interleaverModeAllowed(Bandwidth::Mhz8, Modulation::Qam16, InterleaverMode::One) && interleaverModeAllowed(Bandwidth::Mhz8, Modulation::Qpsk, InterleaverMode::One), "16QAM has no mode one at 8 MHz");
    // annex E, per slot
    CHECK(slotPayloadBits(Bandwidth::Mhz8, Modulation::Bpsk, LdpcRate::Half, RsCode::K176) == 50688, "annex E");
    CHECK(slotPayloadBits(Bandwidth::Mhz8, Modulation::Qam16, LdpcRate::ThreeQuarters, RsCode::K240) == 414720, "annex E");
    CHECK(slotPayloadBits(Bandwidth::Mhz2, Modulation::Bpsk, LdpcRate::Half, RsCode::K176) > 10137.5 &&
          slotPayloadBits(Bandwidth::Mhz2, Modulation::Bpsk, LdpcRate::Half, RsCode::K176) < 10137.7, "annex E, 2 MHz");

    for (int s = 0; s < kSlotsPerFrame; ++s) {
        TransmissionInfo t;
        t.slot = s;
        t.interleaverStart = s & 1;
        t.configToggle = s & 2;
        const TransmissionInfo u = unpackTransmissionInfo(packTransmissionInfo(t));
        CHECK(u.slot == s && u.interleaverStart == t.interleaverStart && u.configToggle == t.configToggle, "indication round trip, slot %d", s);
    }
    TransmissionInfo t;
    t.slot = 32;
    CHECK(packTransmissionInfo(t) == 1, "the high bit of the slot number is bit 0");

    for (int m = 0; m < 3; ++m) {
        const auto mod = (Modulation)m;
        const unsigned count = 1u << bitsPerSymbol(mod);
        double power = 0;
        std::set<std::pair<float, float>> points;
        for (unsigned v = 0; v < count; ++v) {
            const Cplx p = mapSymbol(mod, v);
            power += std::norm(p);
            points.insert({p.real(), p.imag()});
        }
        CHECK(points.size() == count && std::abs(power / count - 1.0) < 1e-5, "constellation %d", m);
    }
    const float a = 1.0f / std::sqrt(10.0f);
    CHECK(std::abs(mapSymbol(Modulation::Qam16, 0xD) - Cplx(-3 * a, -a)) < 1e-6f && std::abs(mapSymbol(Modulation::Qam16, 0x2) - Cplx(a, 3 * a)) < 1e-6f, "16QAM labels of figure 13");
    CHECK(mapSymbol(Modulation::Qpsk, 2).real() < 0 && mapSymbol(Modulation::Qpsk, 2).imag() > 0, "QPSK labels of figure 12");
    return testSummary("cmmb2 params");
}
