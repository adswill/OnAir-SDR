// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// UAT message fields: frames are built field by field from the DO-282B / DO-358 positions and decoded.
#include "dect2/uat/uat_msg.h"
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace dect2;
#include "../common/test_util.h"

// writes `n` bits of v at position "byte.bit" (from 1, bit 1 the most significant)
static void put(uint8_t* d, int byte, int bit, int n, uint32_t v) {
    const int first = (byte - 1) * 8 + bit - 1;
    for (int i = 0; i < n; i++) {
        const int p = first + i;
        const uint8_t m = (uint8_t)(0x80 >> (p & 7));
        if ((v >> (n - 1 - i)) & 1) d[p >> 3] |= m;
        else d[p >> 3] &= (uint8_t)~m;
    }
}

static uint32_t base40(int a, int b, int c) { return (uint32_t)(a * 1600 + b * 40 + c); }

static void airborne() {
    uint8_t d[34] = {};
    put(d, 1, 1, 5, 1);
    put(d, 1, 6, 3, 0);
    put(d, 2, 1, 24, 0xABCDEF);
    const double lsb = 360.0 / 16777216.0;
    put(d, 5, 1, 23, (uint32_t)std::lround((180.0 - 33.5) / lsb));    // 33.5 S
    put(d, 7, 8, 24, (uint32_t)std::lround((360.0 - 118.25) / lsb));  // 118.25 W
    put(d, 10, 8, 1, 0);
    put(d, 11, 1, 12, (10000 + 1000) / 25 + 1);
    put(d, 12, 5, 4, 8);
    put(d, 13, 4, 11, 0x400 | 301);   // 300 kt south
    put(d, 14, 7, 11, 401);           // 400 kt east
    put(d, 16, 2, 11, 0x400 | 0x200 | 11);   // barometric, down, 640 ft/min
    put(d, 17, 5, 1, 1);
    // "AB12", category 3
    put(d, 18, 1, 16, base40(3, 10, 11));
    put(d, 20, 1, 16, base40(1, 2, 36));
    put(d, 22, 1, 16, base40(36, 36, 36));
    put(d, 24, 1, 3, 2);
    put(d, 24, 4, 3, 2);
    put(d, 24, 7, 2, 3);
    put(d, 25, 1, 6, 17);
    put(d, 26, 1, 4, 9);
    put(d, 26, 5, 3, 2);
    put(d, 27, 4, 1, 1);
    put(d, 27, 7, 1, 1);
    put(d, 30, 1, 12, (10500 + 1000) / 25 + 1);
    UatDownlink o;
    uatDecodeDownlink(d, o);
    CHECK(o.address == 0xABCDEF && !o.isTisb() && o.payloadType == 1, "header");
    CHECK(o.positionValid && std::fabs(o.lat + 33.5) < 1e-4 && std::fabs(o.lon + 118.25) < 1e-4, "position %f %f", o.lat, o.lon);
    CHECK(o.altType == UatAltType::Barometric && o.altitudeFt == 10000 && o.nic == 8, "altitude %d", o.altitudeFt);
    CHECK(o.speedValid && o.speedKt == 500 && o.northKt == -300 && o.eastKt == 400, "speed %d", o.speedKt);
    CHECK(o.angleType == UatAngleType::Track && o.angleDeg == 127, "track %d", o.angleDeg);
    CHECK(o.vertRateFpm == -640 && o.vertRateBaro && o.utcCoupled, "vertical %d", o.vertRateFpm);
    CHECK(o.callSignType == UatCallSignType::CallSign && !strcmp(o.callSign, "AB12") && o.emitterCategory == 3, "call sign '%s'", o.callSign);
    CHECK(o.emergency == 2 && o.version == 2 && o.sil == 3 && o.mso == 17 && o.nacP == 9 && o.nacV == 2 && o.ident, "mode status");
    CHECK(o.secondaryAltType == UatAltType::Geometric && o.secondaryAltitudeFt == 10500, "secondary %d", o.secondaryAltitudeFt);

    // supersonic components count in 4 kt steps; flag 0 with four octal digits is a Mode 3/A code
    put(d, 13, 1, 2, 1);
    put(d, 18, 1, 16, base40(3, 7, 6));
    put(d, 20, 1, 16, base40(0, 0, 36));
    put(d, 27, 7, 1, 0);
    uatDecodeDownlink(d, o);
    CHECK(o.speedKt == 2000, "supersonic %d", o.speedKt);
    CHECK(o.callSignType == UatCallSignType::Squawk && !strcmp(o.squawk, "7600"), "squawk '%s'", o.squawk);
}

static void ground() {
    uint8_t d[18] = {};
    put(d, 1, 6, 3, 3);
    put(d, 10, 8, 1, 1);
    put(d, 11, 1, 12, 41);       // 0 ft
    put(d, 13, 1, 2, 2);
    put(d, 13, 4, 11, 16);       // 15 kt
    put(d, 14, 7, 11, (2 << 9) | 128);   // magnetic heading 90
    put(d, 17, 5, 4, 9);
    UatDownlink o;
    uatDecodeDownlink(d, o);
    CHECK(o.isTisb() && o.tisbSiteId == 9, "TIS-B site");
    CHECK(!o.positionValid, "all zero position and NIC is unavailable");
    CHECK(o.altType == UatAltType::Geometric && o.altitudeFt == 0, "altitude");
    CHECK(o.airGround == UatAirGround::Ground && o.speedKt == 15, "ground speed %d", o.speedKt);
    CHECK(o.angleType == UatAngleType::MagneticHeading && o.angleDeg == 90, "heading %d", o.angleDeg);
    CHECK(o.vertRateFpm == 0 && !o.hasModeStatus && o.callSignType == UatCallSignType::None, "no vertical rate, no mode status");

    memset(d, 0, sizeof d);
    uatDecodeDownlink(d, o);
    CHECK(o.altType == UatAltType::None && !o.speedValid && o.angleType == UatAngleType::None, "empty state vector");
}

static void uplink() {
    uint8_t d[432] = {};
    const double lsb = 360.0 / 16777216.0;
    put(d, 1, 1, 23, (uint32_t)std::lround(40.0 / lsb));
    put(d, 3, 8, 24, (uint32_t)std::lround((360.0 - 75.0) / lsb));
    put(d, 6, 8, 1, 1);
    put(d, 7, 1, 1, 1);
    put(d, 7, 3, 1, 1);
    put(d, 7, 4, 5, 21);
    put(d, 8, 1, 4, 6);
    uint8_t* a = d + 8;
    // FIS-B, product 413, time option 0 (hours, minutes), three payload bytes
    put(a, 1, 1, 9, 7);
    uint8_t* f = a + 2;
    put(f, 1, 4, 11, 413);
    put(f, 3, 2, 5, 13);
    put(f, 3, 7, 6, 45);
    f[4] = 1; f[5] = 2; f[6] = 3;
    // FIS-B, product 8, time option 3 (month, day, hours, minutes, seconds), one payload byte
    uint8_t* b = a + 9;
    put(b, 1, 1, 9, 7);
    uint8_t* g = b + 2;
    put(g, 1, 4, 11, 8);
    put(g, 2, 8, 2, 3);
    put(g, 3, 2, 4, 12);
    put(g, 3, 6, 5, 31);
    put(g, 4, 3, 5, 23);
    put(g, 4, 8, 6, 59);
    put(g, 5, 6, 6, 58);
    g[6] = 0x5A;
    // service status frame, then the end marker
    uint8_t* c = a + 18;
    put(c, 1, 1, 9, 2);
    put(c, 2, 5, 4, 15);
    UatUplink o;
    uatDecodeUplink(d, o);
    CHECK(o.positionValid && std::fabs(o.lat - 40) < 1e-4 && std::fabs(o.lon + 75) < 1e-4, "station position");
    CHECK(o.utcCoupled && o.appDataValid && o.slotId == 21 && o.tisbSiteId == 6, "header");
    CHECK(o.frames.size() == 3, "frames %zu", o.frames.size());
    if (o.frames.size() == 3) {
        const UatInfoFrame& x = o.frames[0];
        CHECK(x.fisb && x.productId == 413 && x.hours == 13 && x.minutes == 45 && x.seconds == -1 && x.month == -1, "APDU option 0");
        CHECK(x.payloadLength == 3 && o.appData[x.payloadOffset] == 1 && o.appData[x.payloadOffset + 2] == 3, "payload");
        const UatInfoFrame& y = o.frames[1];
        CHECK(y.fisb && y.productId == 8 && y.month == 12 && y.day == 31 && y.hours == 23 && y.minutes == 59 && y.seconds == 58, "APDU option 3");
        CHECK(y.payloadLength == 1 && o.appData[y.payloadOffset] == 0x5A, "payload");
        CHECK(!o.frames[2].fisb && o.frames[2].type == 15 && o.frames[2].length == 2, "service status");
    }
    // a frame running past the end stops the list
    put(a, 1, 1, 9, 423);
    uatDecodeUplink(d, o);
    CHECK(o.frames.empty(), "overlong frame");
    put(d, 7, 3, 1, 0);
    uatDecodeUplink(d, o);
    CHECK(!o.appDataValid && o.frames.empty(), "application data invalid");
}

int main() {
    airborne();
    ground();
    uplink();
    return testSummary("uat_msg");
}
