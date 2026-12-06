// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Regression tests for the 5.2 aircraft / drone audit fixes (G2a-1, 2, 7; G2b-2, 4, NAN, DJI scaling).
#include "dect2/adsb/adsb_feedin.h"
#include "dect2/dji/dji_proto.h"
#include "dect2/rid/rid_proto.h"
#include "dect2/vdl4/vdl4_proto.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
using namespace dect2;

static int fails = 0;
#define CHECK(c, msg, ...) do { if (!(c)) { fprintf(stderr, "FAIL: " msg "\n", ##__VA_ARGS__); fails++; } } while (0)

static bool vdl4Fed(double lat, double lon, int alt, uint32_t src, Vdl4CprPairer& pr, Vdl4Message& last) {
    bool pos = false;
    for (int odd = 0; odd < 2; odd++) {
        Vdl4BurstFields f; f.src = src; f.srcType = 1; f.msgId = 1;
        f.info = vdl4SyncBurstInfo(lat, lon, alt, odd != 0, src, 1);
        Vdl4Message m;
        vdl4DecodeMessage(f, 136.9e6, m);
        pos = pr.resolve(m, 100.0 + odd);
        last = m;
    }
    return pos;
}

int main() {
    // G2a-1: the old local decode against (0,0) put London at about 3N; a pair must give the real position, south and west included.
    const double pts[][2] = {{51.47, -0.45}, {-33.9, 151.2}, {40.6, -73.8}, {-23.5, -46.6}, {35.5, 139.7}, {64.1, -21.9}};
    for (const auto& p : pts) {
        Vdl4CprPairer pr; Vdl4Message m;
        CHECK(vdl4Fed(p[0], p[1], 35000, 0x4ca2b1, pr, m) && std::fabs(m.lat - p[0]) < 0.05 && std::fabs(m.lon - p[1]) < 0.05, "vdl4 position %.2f %.2f decoded %.3f %.3f", p[0], p[1], m.lat, m.lon);
    }
    // a lone frame has no position (before: a wrong one)
    {
        Vdl4BurstFields f; f.src = 1; f.msgId = 1; f.info = vdl4SyncBurstInfo(51.47, -0.45, 35000, false, 1, 1);
        Vdl4Message m; vdl4DecodeMessage(f, 136.9e6, m);
        CHECK(!m.hasPos, "single CPR frame must not give a position");
        // G2a-2: 35000 ft round trip (the old encoder/decoder pair returned 2232 ft)
        CHECK(m.hasAlt && std::abs(m.altFt - 35000) <= 25, "vdl4 altitude %d", m.altFt);
    }
    // G2b-2: speed byte 255 is unknown also with multiplier 0
    {
        uint8_t b[25] = {0}; b[0] = (rid::Location << 4) | 2; b[1] = 0x20; b[3] = 255;
        rid::Message o;
        CHECK(rid::decodeMessage(b, o) && o.speed < 0, "speed 255 mult 0 must be unknown, got %.2f", o.speed);
        // G2b-4: a short buffer is refused instead of read past its end
        CHECK(!rid::decodeMessage(b, o, 10), "short message refused");
    }
    // Wi-Fi NAN service discovery frame carrying one Location message
    {
        rid::Message l; l.type = rid::Location; l.posValid = true; l.lat = 25.2; l.lon = 55.3; l.speed = 3.0; l.direction = 90;
        uint8_t msg[rid::kMsgSize]; rid::encodeMessage(l, msg);
        std::vector<uint8_t> f(24, 0); f[0] = 0xD0;
        const uint8_t hdr[] = {0x04, 0x09, 0x50, 0x6F, 0x9A, 0x13};
        f.insert(f.end(), hdr, hdr + 6);
        const size_t infoLen = 1 + rid::kMsgSize;
        const size_t alen = 6 + 4 + infoLen;
        f.push_back(0x03); f.push_back((uint8_t)alen); f.push_back(0);
        const uint8_t svc[] = {0x88, 0x69, 0x19, 0x9D, 0x92, 0x09, 1, 0, 0, (uint8_t)infoLen};
        f.insert(f.end(), svc, svc + 10);
        f.push_back(9);
        f.insert(f.end(), msg, msg + rid::kMsgSize);
        int counter = -1; std::vector<rid::Message> out;
        CHECK(rid::fromBeacon(f.data(), f.size(), counter, out) && counter == 9 && out.size() == 1 && out[0].type == rid::Location && std::fabs(out[0].lat - 25.2) < 1e-6, "NAN action frame");
    }
    // G2a-7: SBS parser input hygiene
    {
        AdsbExtUpdate u;
        CHECK(!sbsParseLine("MSG,3,1,1,0x1234,1,x,x,x,x,,38000,,,,,,,0,0,0,0", u), "0x prefix refused");
        CHECK(!sbsParseLine("MSG,3,1,1,-12345,1,x,x,x,x,,38000,,,,,,,0,0,0,0", u), "sign refused");
        CHECK(sbsParseLine("MSG,3,1,1,4840D6,1,x,x,x,x,,nan,,,,,,,0,0,0,0", u) && !u.hasAlt, "nan altitude refused");
        CHECK(sbsParseLine("MSG,3,1,1,4840D6,1,x,x,x,x,,1e300,,,,,,,0,0,0,0", u) && !u.hasAlt, "huge altitude refused");
    }
    // DJI scaling helpers
    {
        dji::DroneId d; d.vNorth = 300; d.vEast = 400; d.yaw = -9000;
        CHECK(std::fabs(d.speedMps() - 5.0) < 1e-9 && std::fabs(d.yawDeg() - 270.0) < 1e-9, "dji speed %.2f yaw %.1f", d.speedMps(), d.yawDeg());
    }
    printf(fails ? "g2fix audit: %d FAILED\n" : "g2fix audit: all passed\n", fails);
    return fails ? 1 : 0;
}
