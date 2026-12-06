// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Hostile-input regressions (audit group 1): CMMB lengths and header bounds, oversize PNG, ATSC3 IP fragments and an "08" SLT integer,
// a Teletext PES that never ends, and RDS alternative-frequency code 250.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <mutex>
#include <string>
#include <vector>
#include <functional>
#include <tuple>
#include "dect2/cmmb/cmmb_mfs.h"
#include "dect2/common/png.h"
#include "dect2/fm/fm_rds.h"
#define private public
#include "dect2/atsc3/atsc3_ip.h"
#include "dect2/tv/teletext.h"
#undef private

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static void putCrc(std::vector<uint8_t>& v, size_t at, size_t len) {
    const uint32_t c = cmmb::mfsCrc32(v.data() + at, len);
    for (int i = 0; i < 4; i++) v[at + len + i] = (uint8_t)(c >> (24 - 8 * i));
}

// a multiplex frame with one subframe of L bytes; sub = the subframe bytes (header already CRC'd)
static std::vector<uint8_t> mfsFrame(const std::vector<uint8_t>& sub, int nsf = 1) {
    const int hdrLen = 12 + 3 * nsf;
    std::vector<uint8_t> f((size_t)hdrLen + 4, 0);
    f[3] = 1;
    f[4] = (uint8_t)hdrLen;
    f[6] = 0x01;   // a non-zero MF_ID (0 is the control table and is skipped)
    f[11] = (uint8_t)nsf;
    for (int s = 0; s < nsf; s++) {
        f[12 + 3 * s + 1] = (uint8_t)(sub.size() >> 8);
        f[12 + 3 * s + 2] = (uint8_t)sub.size();
    }
    putCrc(f, 0, (size_t)hdrLen);
    f.insert(f.end(), sub.begin(), sub.end());
    return f;
}

static void testCmmb() {
    // G1-25: vidLen claims 2 MiB inside a 20 byte subframe
    {
        std::vector<uint8_t> sub(20, 0);
        sub[0] = 5;
        sub[1] = 0x40;   // video present
        sub[2] = 0xFF; sub[3] = 0xFF; sub[4] = 0xF8;   // vidLen 0x1FFFFF, nVid 0
        putCrc(sub, 0, 5);
        const std::vector<uint8_t> f = mfsFrame(sub);
        cmmb::MfsToTs m;
        size_t pk = 0;
        m.setSink([&](const uint8_t*) { pk++; });
        std::vector<uint8_t> exact(f.begin(), f.end());   // exact-size heap buffer: an overread is visible to a sanitiser
        m.feedFrame(exact.data(), exact.size());
        CHECK(m.stats().videoAus == 0 && pk == 0, "oversize vidLen produced output");
    }
    // G1-26: subframe header of 2 bytes whose flags ask for 24 more bits; the CRC-checked header ends before them
    {
        std::vector<uint8_t> sub(6, 0);
        sub[0] = 2;
        sub[1] = 0x40;
        putCrc(sub, 0, 2);
        cmmb::MfsToTs m;
        const std::vector<uint8_t> f = mfsFrame(sub);
        m.feedFrame(f.data(), f.size());
        CHECK(m.stats().subframes == 0, "truncated subframe header was accepted");
    }
    // G1-26: multiplex header that stops before its 15 subframe lengths
    {
        std::vector<uint8_t> f(16, 0);
        f[3] = 1;
        f[4] = 12;
        f[6] = 0x01;
        f[11] = 15;
        putCrc(f, 0, 12);
        f.resize(64, 0);
        cmmb::MfsToTs m;
        CHECK(!m.feedFrame(f.data(), f.size()), "truncated multiplex header was accepted");
    }
}

static void be32(std::vector<uint8_t>& v, uint32_t x) { for (int i = 3; i >= 0; i--) v.push_back((uint8_t)(x >> (8 * i))); }

static void testPng() {
    std::vector<uint8_t> p = {137, 80, 78, 71, 13, 10, 26, 10};
    be32(p, 13); p.insert(p.end(), {'I', 'H', 'D', 'R'});
    be32(p, 16384); be32(p, 16384);
    p.insert(p.end(), {8, 6, 0, 0, 0}); be32(p, 0);
    be32(p, 8); p.insert(p.end(), {'I', 'D', 'A', 'T', 0x78, 0x01, 0, 0, 0, 0, 0, 0}); be32(p, 0);
    be32(p, 0); p.insert(p.end(), {'I', 'E', 'N', 'D'}); be32(p, 0);
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    CHECK(!decodePng(p.data(), p.size(), w, h, rgba) && rgba.empty(), "16384x16384 PNG was not refused");
}

static void testAtsc3() {
    using namespace dect2::atsc3;
    const std::string xml = "<SLT bsid=\"08\"><Service serviceId=\"08\" majorChannelNo=\"09\" serviceCategory=\"1\"/></SLT>";
    const std::vector<uint8_t> t = makeLls(1, 0, 1, xml);
    const LlsTable l = parseLls(t.data(), t.size());
    CHECK(l.ok && !l.slt.services.empty() && l.slt.services[0].serviceId == 8 && l.slt.services[0].majorChannel == 9, "SLT '08' parsed as %d",
          l.slt.services.empty() ? -1 : l.slt.services[0].serviceId);
    CHECK(!l.slt.bsid.empty() && l.slt.bsid[0] == 8, "bsid '08'");
    // first fragments only, 500 different datagram ids: the reassembly table stays bounded and nothing crashes
    IpReceiver rx;
    std::vector<uint8_t> payload(3000, 0x55);
    for (int id = 1; id <= 500; id++) {
        const auto pk = makeUdpPackets(0x0A000001, 0x0A000002, 1000, 2000, payload, id, 600);
        UdpDatagram d;
        rx.push(pk[0].data(), pk[0].size(), d);
    }
    CHECK(rx.frags_.size() <= 64, "fragment table holds %zu entries", rx.frags_.size());
}

static void testTeletext() {
    TeletextDecoder d;
    d.setPid(100);
    uint8_t pkt[188];
    int cc = 0;
    for (int i = 0; i < 100000; i++) {
        std::fill(pkt, pkt + 188, 0xFF);
        pkt[0] = 0x47;
        pkt[1] = (i == 0 ? 0x40 : 0x00);
        pkt[2] = 100;
        pkt[3] = (uint8_t)(0x10 | (cc++ & 15));
        if (i == 0) { pkt[4] = 0; pkt[5] = 0; pkt[6] = 1; pkt[7] = 0xBD; pkt[8] = 0; pkt[9] = 0; }   // PES length 0 (unbounded), never closed
        d.feedTs(pkt);
        if (d.pes_.size() > 70000) break;
    }
    CHECK(d.pes_.size() <= 70000, "PES buffer grew to %zu bytes", d.pes_.size());
}

static void testRdsAf() {
    RdsDecoder d;
    auto send = [&](uint16_t b, uint16_t c, uint16_t dd) {
        const uint16_t g[4] = {0x4A21, b, c, dd};
        const uint8_t e[4] = {0, 0, 0, 0};
        for (int i = 0; i < 2; i++) d.onGroup(g, e, 1e9);
    };
    auto B0 = [](int low) { return (uint16_t)(0 << 12 | 1 << 10 | 10 << 5 | low); };
    // list: count 226, FM 90.5 (30), then code 250 followed by MF code 40 (not FM 91.5 MHz), then FM 92.0 (45)
    send(B0(8), (uint16_t)(226 << 8 | 30), (uint16_t)('T' << 8 | 'E'));
    send(B0(9), (uint16_t)(250 << 8 | 40), (uint16_t)('S' << 8 | 'T'));
    send(B0(10), (uint16_t)(45 << 8 | 205), (uint16_t)('F' << 8 | 'M'));
    const auto& v = d.info.afMhz;
    CHECK(v.size() == 2 && std::fabs(v[0] - 90.5) < 0.01 && std::fabs(v[1] - 92.0) < 0.01, "AF list has %zu entries (first %.1f)", v.size(), v.empty() ? 0.0 : v[0]);
}

int main() {
    testCmmb();
    testPng();
    testAtsc3();
    testTeletext();
    testRdsAf();
    if (fails) { printf("%d failure(s)\n", fails); return 1; }
    printf("g1_robust OK\n");
    return 0;
}
