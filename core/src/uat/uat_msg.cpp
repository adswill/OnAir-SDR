// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/uat/uat_msg.h"
#include <cmath>
#include <cstring>

namespace dect2 {
namespace {

// Field of `n` bits (n <= 32) starting at DO-282B position "byte.bit" (both counted from 1, bit 1 the most significant).
uint32_t field(const uint8_t* d, int byte, int bit, int n) {
    const int first = (byte - 1) * 8 + bit - 1;
    uint32_t v = 0;
    for (int i = first; i < first + n; i++) v = (v << 1) | ((d[i >> 3] >> (7 - (i & 7))) & 1u);
    return v;
}

constexpr double kAngleLsb = 360.0 / 16777216.0;

void position(uint32_t rawLat, uint32_t rawLon, double& lat, double& lon) {
    lat = rawLat * kAngleLsb;
    if (lat > 90.0) lat -= 180.0;
    lon = rawLon * kAngleLsb;
    if (lon > 180.0) lon -= 360.0;
}

void altitude(uint32_t code, bool geometric, UatAltType& type, int& feet) {
    if (code == 0) return;
    type = geometric ? UatAltType::Geometric : UatAltType::Barometric;
    feet = ((int)code - 1) * 25 - 1000;
}

// sign bit (1 = south or west) and magnitude + 1 in 10 bits
bool component(uint32_t f, int scale, int& kt) {
    const int m = (int)(f & 0x3FF);
    if (m == 0) return false;
    kt = (m - 1) * scale;
    if (f & 0x400) kt = -kt;
    return true;
}

void stateVector(const uint8_t* d, UatDownlink& o) {
    o.hasStateVector = true;
    const uint32_t rawLat = field(d, 5, 1, 23), rawLon = field(d, 7, 8, 24);
    o.nic = (int)field(d, 12, 5, 4);
    if (rawLat || rawLon || o.nic) {
        o.positionValid = true;
        position(rawLat, rawLon, o.lat, o.lon);
    }
    altitude(field(d, 11, 1, 12), field(d, 10, 8, 1) != 0, o.altType, o.altitudeFt);
    o.airGround = (UatAirGround)field(d, 13, 1, 2);
    const uint32_t north = field(d, 13, 4, 11), east = field(d, 14, 7, 11), vert = field(d, 16, 2, 11);

    if (o.airGround == UatAirGround::Subsonic || o.airGround == UatAirGround::Supersonic) {
        const int scale = o.airGround == UatAirGround::Supersonic ? 4 : 1;
        o.nsValid = component(north, scale, o.northKt);
        o.ewValid = component(east, scale, o.eastKt);
        if (o.nsValid && o.ewValid) {
            o.speedValid = true;
            o.speedKt = (int)std::lround(std::hypot((double)o.northKt, (double)o.eastKt));
            if (o.northKt || o.eastKt) {
                const double deg = std::atan2((double)o.eastKt, (double)o.northKt) * (180.0 / 3.14159265358979323846);
                o.angleType = UatAngleType::Track;
                o.angleDeg = ((int)std::lround(deg) + 360) % 360;
            }
        }
        const int m = (int)(vert & 0x1FF);
        if (m) {
            o.vertRateValid = true;
            o.vertRateBaro = (vert & 0x400) != 0;
            o.vertRateFpm = (m - 1) * 64;
            if (vert & 0x200) o.vertRateFpm = -o.vertRateFpm;
        }
    } else if (o.airGround == UatAirGround::Ground) {
        const int speed = (int)(north & 0x3FF);
        if (speed) { o.speedValid = true; o.speedKt = speed - 1; }
        const int kind = (int)(east >> 9);
        if (kind) {
            o.angleType = kind == 1 ? UatAngleType::Track : kind == 2 ? UatAngleType::MagneticHeading : UatAngleType::TrueHeading;
            o.angleDeg = (int)std::lround((east & 0x1FF) * (360.0 / 512.0)) % 360;
        }
        o.sizeCode = (int)(vert >> 7);
        o.positionOffsetApplied = (vert & 0x40) != 0;
    }

    if (o.isTisb()) o.tisbSiteId = (int)field(d, 17, 5, 4);
    else o.utcCoupled = field(d, 17, 5, 1) != 0;
}

void modeStatus(const uint8_t* d, UatDownlink& o) {
    static const char kAlphabet[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ    ";   // 36 space, 37..39 reserved
    o.hasModeStatus = true;
    char text[9] = {};
    int n = 0;
    for (int w = 0; w < 3; w++) {
        const uint32_t v = field(d, 18 + 2 * w, 1, 16);
        if (w == 0) o.emitterCategory = (int)(v / 1600);
        else text[n++] = kAlphabet[(v / 1600) % 40];
        text[n++] = kAlphabet[(v / 40) % 40];
        text[n++] = kAlphabet[v % 40];
    }
    while (n > 0 && text[n - 1] == ' ') text[--n] = 0;

    o.emergency = (int)field(d, 24, 1, 3);
    o.version = (int)field(d, 24, 4, 3);
    o.sil = (int)field(d, 24, 7, 2);
    o.mso = (int)field(d, 25, 1, 6);
    o.nacP = (int)field(d, 26, 1, 4);
    o.nacV = (int)field(d, 26, 5, 3);
    o.nicBaro = (int)field(d, 26, 8, 1);
    o.uatIn = field(d, 27, 1, 1) != 0;
    o.esIn = field(d, 27, 2, 1) != 0;
    o.raActive = field(d, 27, 3, 1) != 0;
    o.ident = field(d, 27, 4, 1) != 0;
    o.atcServices = field(d, 27, 5, 1) != 0;
    o.magneticReference = field(d, 27, 6, 1) != 0;

    if (n == 0) return;
    bool code = n == 4;
    for (int i = 0; i < n && code; i++) code = text[i] >= '0' && text[i] <= '7';
    // The call sign flag arrived with version 2: older equipment sends it as 0 with a call sign.
    if (field(d, 27, 7, 1) || (!code && o.version < 2)) {
        o.callSignType = UatCallSignType::CallSign;
        std::memcpy(o.callSign, text, 9);
    } else if (code) {
        o.callSignType = UatCallSignType::Squawk;
        std::memcpy(o.squawk, text, 4);
    }
}

} // namespace

void uatDecodeDownlink(const uint8_t* d, UatDownlink& o) {
    o = UatDownlink();
    o.payloadType = (int)field(d, 1, 1, 5);
    o.addressQualifier = (int)field(d, 1, 6, 3);
    o.address = field(d, 2, 1, 24);
    const int t = o.payloadType;
    if (t > 10) return;
    stateVector(d, o);
    if (t == 1 || t == 3) modeStatus(d, o);
    if (t == 1 || t == 2 || t == 5 || t == 6)
        altitude(field(d, 30, 1, 12), field(d, 10, 8, 1) == 0, o.secondaryAltType, o.secondaryAltitudeFt);
}

void uatDecodeUplink(const uint8_t* d, UatUplink& o) {
    o = UatUplink();
    o.positionValid = field(d, 6, 8, 1) != 0;
    if (o.positionValid) position(field(d, 1, 1, 23), field(d, 3, 8, 24), o.lat, o.lon);
    o.utcCoupled = field(d, 7, 1, 1) != 0;
    o.appDataValid = field(d, 7, 3, 1) != 0;
    o.slotId = (int)field(d, 7, 4, 5);
    o.tisbSiteId = (int)field(d, 8, 1, 4);
    std::memcpy(o.appData, d + 8, kUatAppDataBytes);
    if (!o.appDataValid) return;

    int at = 0;
    while (at + 2 <= kUatAppDataBytes) {
        const uint8_t* h = o.appData + at;
        UatInfoFrame f;
        f.length = (int)field(h, 1, 1, 9);
        f.type = (int)field(h, 2, 5, 4);
        if (f.length == 0 && f.type == 0) break;
        f.offset = at + 2;
        if (f.offset + f.length > kUatAppDataBytes) break;
        at = f.offset + f.length;

        if (f.type == 0 && f.length >= 2) {
            const uint8_t* a = o.appData + f.offset;
            const int option = (int)field(a, 2, 8, 1) * 2 + (f.length >= 3 ? (int)field(a, 3, 1, 1) : 0);
            static const int kHeaderBytes[4] = {4, 5, 5, 6};
            const int header = kHeaderBytes[option];
            if (f.length >= header) {
                f.fisb = true;
                f.aFlag = field(a, 1, 1, 1) != 0;
                f.gFlag = field(a, 1, 2, 1) != 0;
                f.pFlag = field(a, 1, 3, 1) != 0;
                f.productId = (int)field(a, 1, 4, 11);
                f.segmented = field(a, 2, 7, 1) != 0;
                int bit = 18;   // first bit after the two time option bits, counted from 1
                auto take = [&](int n) {
                    const int v = (int)field(a, (bit - 1) / 8 + 1, (bit - 1) % 8 + 1, n);
                    bit += n;
                    return v;
                };
                if (option >= 2) { f.month = take(4); f.day = take(5); }
                f.hours = take(5);
                f.minutes = take(6);
                if (option & 1) f.seconds = take(6);
                f.payloadOffset = f.offset + header;
                f.payloadLength = f.length - header;
            }
        }
        o.frames.push_back(f);
    }
}

} // namespace dect2
