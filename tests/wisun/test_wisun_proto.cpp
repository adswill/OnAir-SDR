// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-SUN frame layer: check values, channel plans and builder / parser round trips.
#include "dect2/wisun/wisun_proto.h"
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace dect2::wisun;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)

static void phy() {
    const uint8_t* digits = (const uint8_t*)"123456789";
    CHECK(crc32(digits, 9) == 0xCBF43926u);
    uint8_t w[8] = {};
    whiten(w, sizeof w);
    const uint8_t key[8] = {0xf0, 0x0e, 0xcd, 0xf6, 0xc2, 0x19, 0x12, 0x75};
    CHECK(std::memcmp(w, key, 8) == 0);
    const Phr p = parsePhr(0x0883);
    CHECK(!p.modeSwitch && !p.fcs2 && p.whitened && p.length == 131);
    CHECK(buildPhr(p) == 0x0883);
    for (bool two : {false, true}) {
        std::vector<uint8_t> f(digits, digits + 9);
        addFcs(f, two);
        CHECK(f.size() == (two ? 11u : 13u));
        CHECK(fcsOk(f.data(), f.size(), two));
        f[3] ^= 1;
        CHECK(!fcsOk(f.data(), f.size(), two));
    }
}

static void plans() {
    const auto anz = plansOf("ANZ");
    CHECK(anz.size() == 2);
    if (anz.size() != 2) return;
    CHECK(channelOf(anz[1], 916.2) == 2);
    CHECK(channelOf(anz[1], 927.0) == 29);
    CHECK(channelOf(anz[1], 914.0) == -1);
    CHECK(std::fabs(channelMhz(anz[0], 63) - 927.8) < 1e-6);
    for (const ChannelPlan& p : channelPlans()) {
        const BandPlan* b = bandPlan(p.region);
        CHECK(b != nullptr);
        if (!b) continue;
        CHECK(channelMhz(p, 0) >= b->loMhz && channelMhz(p, p.channels - 1) <= b->hiMhz);
    }
    for (const ChannelPlan& p : plansOf("BZ")) CHECK(channelOf(p, 910.0) == -1);
    CHECK(bandPlan("nowhere") == nullptr);
    CHECK(std::string(bandPlanFor(915).id) == "ANZ");
    CHECK(std::string(bandPlanFor(902).id) == "NA");
    CHECK(std::string(bandPlanFor(870).id) == "EU870");
    CHECK(std::string(regDomainName(0x10)) == "Singapore (866 MHz)");
}

static void announcement() {
    Build b;
    b.utt = PA;
    b.src = 0x00124BFFFE1A2B3CULL;
    b.srcPanPresent = true;
    b.pan = 0x7A31;
    b.ufsi = 0x123456;
    b.us.present = true;
    b.us.dwellMs = 255;
    b.us.regDomain = 0x08;
    b.us.opClass = 2;
    b.us.chFunction = 2;
    b.panIe = true;
    b.panSize = 3;
    b.routingCost = 128;
    b.tpsVersion = 2;
    b.netName = "OnAir-Test-FAN";
    b.panVersion = 7;
    b.gtkHash = true;
    b.phyModes = {3, 5};
    const std::vector<uint8_t> m = buildMpdu(b);
    const Frame f = parse(m.data(), m.size());
    CHECK(f.ok && f.type == Data && f.version == 2 && !f.secured);
    CHECK(f.utt == PA && f.ufsi == 0x123456 && f.seq == -1);
    CHECK(f.srcExt == b.src && f.destMode == 0 && f.hasSrcPan && f.srcPan == 0x7A31);
    CHECK(f.us.present && f.us.dwellMs == 255 && f.us.regDomain == 8 && f.us.opClass == 2 && f.us.chFunction == 2);
    CHECK(scheduleText(f.us) == "Australia / NZ class 2, DH1CF, dwell 255 ms");
    CHECK(f.hasPanIe && f.panSize == 3 && f.routingCost == 128 && f.tpsVersion == 2 && f.useParentBs);
    CHECK(f.hasNetName && f.netName == b.netName && f.panVersion == 7 && f.hasGtkHash);
    CHECK(f.phyModes == b.phyModes);
    CHECK(srcText(f) == "00:12:4B:FF:FE:1A:2B:3C");
    CHECK(dstText(f) == "broadcast");
}

static void unicast() {
    Build e;
    e.utt = Eapol;
    e.src = 0x02A1B2FFFEC3D4E5ULL;
    e.dst = 0x000D6FFFFE445566ULL;
    e.seq = 1;
    e.ackReq = true;
    e.ea = 0x00124BFFFE1A2B3CULL;
    e.rslDbm = -86;
    e.mpxId = 1;
    e.kmpId = 1;
    e.payload = {0x03, 0x00, 0x00, 0x05, 0x02, 0x01, 0x00, 0x05, 0x01};
    std::vector<uint8_t> m = buildMpdu(e);
    Frame f = parse(m.data(), m.size());
    CHECK(f.ok && f.utt == Eapol && f.seq == 1 && f.ackReq);
    CHECK(f.destExt == e.dst && f.srcExt == e.src && f.eaEui == e.ea && f.rslDbm == -86);
    CHECK(f.mpxId == 1 && f.kmpId == 1 && f.eapCode == 2 && f.eapType == 1);

    Build s;
    s.src = e.src;
    s.dst = e.dst;
    s.secured = true;
    s.frameCounter = 417967;
    s.bt = true;
    s.bsn = 0x3995;
    s.bio = 0xB5;
    s.lbc = true;
    s.payload.assign(40, 0xA7);
    m = buildMpdu(s);
    f = parse(m.data(), m.size());
    CHECK(f.ok && f.secured && f.encrypted && f.secLevel == 6 && f.keyIdMode == 1 && f.keyIndex == 1);
    CHECK(f.frameCounter == 417967 && f.hasBt && f.bsn == 0x3995 && f.bio == 0xB5);
    CHECK(f.hasLbc && f.lfnBcastMs == 60000);
    CHECK(f.payloadLen == 40 && f.payloadAt + f.payloadLen == m.size());
}

static void explicitPlan() {
    Build x;
    x.src = 0x02A1B2FFFEC3D4E5ULL;
    x.bs.present = true;
    x.bs.bcastIntervalMs = 1020;
    x.bs.bsi = 0x3995;
    x.bs.dwellMs = 255;
    x.bs.chPlan = 1;
    x.bs.ch0Mhz = 915.2;
    x.bs.spacingCode = 1;
    x.bs.numChannels = 32;
    x.bs.chFunction = 0;
    x.bs.fixedChannel = 5;
    const std::vector<uint8_t> m = buildMpdu(x);
    const Frame f = parse(m.data(), m.size());
    CHECK(f.ok && f.bs.present && f.bs.bcastIntervalMs == 1020 && f.bs.bsi == 0x3995);
    CHECK(f.bs.chPlan == 1 && std::fabs(f.bs.ch0Mhz - 915.2) < 1e-6 && f.bs.spacingCode == 1 && f.bs.numChannels == 32);
    CHECK(f.bs.fixedChannel == 5);
}

int main() {
    phy();
    plans();
    announcement();
    unicast();
    explicitPlan();
    if (!failures) std::printf("wisun proto: all passed\n");
    return failures ? 1 : 0;
}
