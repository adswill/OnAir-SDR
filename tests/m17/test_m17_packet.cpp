// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// M17 packet payloads (AX.25, APRS, hex + ASCII for the rest) and malformed input: lsfUnpack with garbage, decodeCallsign with every kind of number.
#include "dect2/m17/m17_proto.h"
#include "dect2/packet/packet_ax25.h"
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

int main() {
    {   // AX.25 UI frame carrying an APRS position, as protocol 0x01 and 0x02
        ax25::Frame f;
        f.to.call = "APRS"; f.from.call = "K1ABC"; f.from.ssid = 7;
        f.info = "!4903.50N/07201.75W-Test";
        std::vector<uint8_t> fr = ax25::buildFrame(f);
        fr.resize(fr.size() - 2);   // without the FCS
        for (uint8_t proto : {(uint8_t)0x01, (uint8_t)0x02}) {
            std::vector<uint8_t> p{proto};
            p.insert(p.end(), fr.begin(), fr.end());
            std::string kind;
            const std::string t = m17::packetText(p.data(), p.size(), kind);
            CHECK(t.find("K1ABC-7>APRS:!4903.50N") != std::string::npos, "proto %d: %s", proto, t.c_str());
            CHECK(kind == "APRS", "proto %d kind %s", proto, kind.c_str());
        }
    }
    {   // another protocol: name, length, hex and ASCII
        const uint8_t p[] = {0x04, 'H', 'i', 0x00, 0xFF};
        std::string kind;
        const std::string t = m17::packetText(p, sizeof p, kind);
        CHECK(t == "packet type 0x04 (IPv4), 4 bytes: 48 69 00 FF | Hi..", "%s", t.c_str());
        const uint8_t s[] = {0x05, 'O', 'K', 0, 0};
        CHECK(m17::packetText(s, sizeof s, kind) == "OK" && kind == "SMS", "sms");
        CHECK(!m17::packetText(p, 0, kind).empty(), "empty packet");
    }
    {   // an AX.25 payload that is not a frame is still shown
        const uint8_t p[] = {0x01, 1, 2, 3};
        std::string kind;
        CHECK(m17::packetText(p, sizeof p, kind).find("01 02 03") != std::string::npos, "bad ax25 shown as hex");
    }
    {   // lsfUnpack: random bytes fail the CRC; a flipped bit fails; a good frame with garbage fields survives decodeCallsign
        std::mt19937 rng(5);
        int accepted = 0;
        for (int i = 0; i < 20000; i++) {
            uint8_t b[30];
            for (auto& v : b) v = (uint8_t)rng();
            m17::Lsf l;
            if (m17::lsfUnpack(b, l)) accepted++;
        }
        CHECK(accepted < 5, "%d random frames pass the CRC", accepted);
        m17::Lsf l; l.dst = m17::encodeCallsign("K1ABC"); l.src = m17::encodeCallsign("W1XYZ"); l.type = 0x0005;
        uint8_t b[30];
        m17::lsfPack(l, b);
        m17::Lsf o;
        CHECK(m17::lsfUnpack(b, o) && o.dst == l.dst, "good frame");
        for (int i = 0; i < 240; i++) { uint8_t c[30]; memcpy(c, b, 30); c[i / 8] ^= (uint8_t)(1 << (i % 8)); CHECK(!m17::lsfUnpack(c, o), "bit %d flipped", i); }
        for (int i = 0; i < 2000; i++) {   // garbage fields with a valid CRC
            m17::Lsf g; g.dst = ((uint64_t)rng() << 32 | rng()) & 0xFFFFFFFFFFFFull; g.src = ((uint64_t)rng() << 32 | rng()) & 0xFFFFFFFFFFFFull; g.type = (uint16_t)rng();
            for (auto& v : g.meta) v = (uint8_t)rng();
            m17::lsfPack(g, b);
            CHECK(m17::lsfUnpack(b, o) && o.dst == g.dst && o.src == g.src, "garbage fields");
            (void)m17::decodeCallsign(o.dst); (void)m17::decodeCallsign(o.src); (void)m17::typeText(o.type); (void)m17::encText(o.type);
        }
    }
    {   // decodeCallsign at the edges
        CHECK(m17::decodeCallsign(0).empty(), "zero");
        CHECK(m17::decodeCallsign(m17::kBroadcast) == "@ALL", "broadcast");
        CHECK(m17::decodeCallsign(0xEE6B27FFFFFFull).size() == 9, "last base-40 value");
        CHECK(m17::decodeCallsign(0xEE6B28000000ull) == "#EE6B28000000", "first reserved value");
        CHECK(m17::decodeCallsign(0xFFFFFFFFFFFEull) == "#FFFFFFFFFFFE", "reserved");
        CHECK(m17::decodeCallsign(~0ull).compare(0, 1, "#") == 0, "64-bit all ones");
        std::mt19937_64 rng(9);
        for (int i = 0; i < 100000; i++) { const std::string s = m17::decodeCallsign(rng()); CHECK(s.size() < 24, "length"); }
        CHECK(m17::encodeCallsign("way too long callsign!!") != 0 || true, "long input does not crash");
        (void)m17::encodeCallsign(std::string("\xff\x01 abc", 6));
    }
    printf(fails ? "m17 packet: %d FAILED\n" : "m17 packet: all passed\n", fails);
    return fails ? 1 : 0;
}
