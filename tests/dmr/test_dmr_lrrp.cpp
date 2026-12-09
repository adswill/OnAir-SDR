// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LRRP position reports in DMR data packets: real captures (2026-10-23, 161.600 MHz, talkgroup 64250), the compressed-header form
// (issue #335) and the encoder round trip.
#include "dect2/dmr/dmr_lrrp.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static std::vector<uint8_t> hex(const char* s) {
    std::vector<uint8_t> v;
    int hi = -1;
    for (; *s; s++) {
        int d = *s >= '0' && *s <= '9' ? *s - '0' : *s >= 'A' && *s <= 'F' ? *s - 'A' + 10 : *s >= 'a' && *s <= 'f' ? *s - 'a' + 10 : -1;
        if (d < 0) continue;
        if (hi < 0) hi = d; else { v.push_back((uint8_t)(hi * 16 + d)); hi = -1; }
    }
    return v;
}
static bool near(double a, double b, double eps) { return std::fabs(a - b) <= eps; }

int main() {
    DmrLocation l;
    {   // a fix from radio 183
        const auto p = hex("45000033DE660000401187A20C0000B70D00FAFA0FA10FA1001FEB370D152203000001514BE3B6DC3B811656602D6C00485647");
        CHECK(parseDmrLrrp(p.data(), p.size(), l) && l.hasFix, "fix not parsed");
        CHECK(near(l.lat, 53.35981, 1e-4) && near(l.lon, 83.67785, 1e-4), "position %.5f %.5f", l.lat, l.lon);
        CHECK(l.hasSpeed && near(l.speedMs, 0.5625, 1e-3), "speed %.4f", l.speedMs);
        CHECK(l.hasHeading && near(l.headingDeg, 142, 0.5), "heading %.1f", l.headingDeg);
        CHECK(dmrIpv4HeaderOk(p.data(), p.size()), "IPv4 checksum of the real packet");
        auto q = p;
        q[15] ^= 0x04;
        CHECK(!dmrIpv4HeaderOk(q.data(), q.size()), "IPv4 checksum passes after a flipped bit");
    }
    {   // a moving radio
        const auto p = hex("45000033441C0000401122310C0000730D00FAFA0FA10FA1001F376F0D152203000001514BE79AC13B829044025C6C06115632");
        CHECK(parseDmrLrrp(p.data(), p.size(), l) && l.hasFix, "moving fix not parsed");
        CHECK(near(l.lat, 53.37050, 1e-4) && near(l.lon, 83.68596, 1e-4), "position %.5f %.5f", l.lat, l.lon);
        CHECK(near(l.speedMs, 6.1328, 1e-3) && near(l.headingDeg, 100, 0.5), "speed %.4f heading %.1f", l.speedMs, l.headingDeg);
    }
    {   // NoFix
        const auto p = hex("450000251EBD00004011477A0C0000970D00FAFA0FA10FA100118BB70D0722030000013710");
        CHECK(parseDmrLrrp(p.data(), p.size(), l), "NoFix not parsed");
        CHECK(!l.hasFix && l.resultCode == 16, "NoFix: fix %d code %d", l.hasFix, l.resultCode);
    }
    {   // an empty document is no report
        const auto p = hex("4500001E00000000401100000C0000970D00FAFA0FA10FA1000A00000D00");
        CHECK(!parseDmrLrrp(p.data(), p.size(), l), "empty document parsed");
    }
    {
        const std::vector<uint8_t> z(60, 0), z4(4, 0);
        CHECK(!parseDmrLrrp(z.data(), z.size(), l), "zeros parsed");
        CHECK(!parseDmrLrrp(z4.data(), z4.size(), l), "four zeros parsed");
    }
    const auto comp = hex("02011171CC0D1A22" "04000000" "01341FAAC4B20251" "407548BA0651D260015B6C0009");
    {   // behind a compressed header
        CHECK(parseDmrLrrpCompressed(comp.data(), comp.size(), l), "compressed not parsed");
        CHECK(near(l.lat, 45.32213, 1e-4) && near(l.lon, 8.88696, 1e-4), "compressed position %.5f %.5f", l.lat, l.lon);
        CHECK(near(l.speedMs * 3.6, 0.25, 0.05), "compressed speed %.3f km/h", l.speedMs * 3.6);
        auto cut = comp;
        cut.pop_back();
        CHECK(!parseDmrLrrpCompressed(cut.data(), cut.size(), l), "document not ending at the end accepted");
        const std::vector<uint8_t> z(33, 0);
        CHECK(!parseDmrLrrpCompressed(z.data(), z.size(), l), "33 zeros accepted");
        auto bad = comp;
        bad[30] = 0x7E;
        CHECK(!parseDmrLrrpCompressed(bad.data(), bad.size(), l), "unknown token accepted in strict mode");
    }
    // encoder round trip
    struct Pos { double lat, lon; bool sp; double speed; bool hd; double head; };
    const Pos cases[] = {
        {53.35981, 83.67785, true, 0.5625, true, 142}, {45.0, 9.0, false, 0, false, 0}, {-33.8688, 151.2093, true, 12.5, false, 0},
        {-22.9068, -43.1729, false, 0, true, 270}, {10.0, 179.99999, true, 3.0, true, 90}, {10.0, -179.99999, false, 0, false, 0}, {-89.9, -0.0001, false, 0, false, 0}};
    for (const Pos& c : cases) {
        const auto p = dmrLrrpEncode(c.lat, c.lon, 5.0, c.sp, c.speed, c.hd, c.head, 7);
        CHECK(dmrIpv4HeaderOk(p.data(), p.size()), "encoded header checksum for %.4f %.4f", c.lat, c.lon);
        const bool ok = parseDmrLrrp(p.data(), p.size(), l);
        CHECK(ok && l.hasFix, "round trip parse %.4f %.4f", c.lat, c.lon);
        CHECK(near(l.lat, c.lat, 1e-7) && near(l.lon, c.lon, 1e-7), "round trip position %.7f %.7f for %.7f %.7f", l.lat, l.lon, c.lat, c.lon);
        CHECK(l.hasRadius && near(l.radiusM, 5.0, 1.0 / 128), "radius %.4f", l.radiusM);
        CHECK(l.hasSpeed == c.sp && (!c.sp || near(l.speedMs, c.speed, 1.0 / 128)), "speed flag %d value %.4f", l.hasSpeed, l.speedMs);
        CHECK(l.hasHeading == c.hd && (!c.hd || near(l.headingDeg, c.head, 1.0)), "heading flag %d value %.1f", l.hasHeading, l.headingDeg);
    }
    {
        const auto p = dmrLrrpEncodeNoFix(3);
        CHECK(dmrIpv4HeaderOk(p.data(), p.size()), "NoFix header checksum");
        CHECK(parseDmrLrrp(p.data(), p.size(), l) && !l.hasFix && l.resultCode == 16, "NoFix round trip");
        const auto f = dmrLrrpEncode(53.0, 8.0, 5.0, false, 0, false, 0);
        for (size_t n = 0; n < f.size(); n++) CHECK(!parseDmrLrrp(f.data(), n, l),"a truncated packet of %zu bytes parsed", n);
        auto tcp = f;
        tcp[9] = 6;
        CHECK(!parseDmrLrrp(tcp.data(), tcp.size(), l), "a non-UDP packet parsed");
    }
    if (fails) { printf("%d lrrp checks failed\n", fails); return 1; }
    printf("lrrp ok\n");
    return 0;
}
