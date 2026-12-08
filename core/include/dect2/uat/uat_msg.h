// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// UAT (978 MHz) message fields (RTCA DO-282B downlink and ground uplink, FIS-B APDU header of DO-358).
#pragma once
#include <cstdint>
#include <vector>

namespace dect2 {

enum class UatCallSignType { None, CallSign, Squawk };
enum class UatAltType { None, Barometric, Geometric };
enum class UatAngleType { None, Track, MagneticHeading, TrueHeading };
enum class UatAirGround { Subsonic = 0, Supersonic = 1, Ground = 2, Reserved = 3 };

struct UatDownlink {
    int payloadType = 0;
    int addressQualifier = 0;
    uint32_t address = 0;
    bool isTisb() const { return addressQualifier == 2 || addressQualifier == 3; }

    // state vector (payload types 0..10)
    bool hasStateVector = false;
    bool positionValid = false;
    double lat = 0, lon = 0;              // degrees
    UatAltType altType = UatAltType::None;
    int altitudeFt = 0;
    int nic = 0;
    UatAirGround airGround = UatAirGround::Subsonic;
    bool nsValid = false, ewValid = false;
    int northKt = 0, eastKt = 0;          // airborne velocity components, south and west negative
    bool speedValid = false;
    int speedKt = 0;
    UatAngleType angleType = UatAngleType::None;
    int angleDeg = 0;                     // 0..359
    int vertRateFpm = 0;                  // 0 when absent or level
    bool vertRateValid = false, vertRateBaro = false;
    int sizeCode = 0;                     // on ground: aircraft/vehicle length and width code (0 = none)
    bool positionOffsetApplied = false;
    bool utcCoupled = false;              // ADS-B
    int tisbSiteId = 0;                   // TIS-B

    // mode status (payload types 1 and 3)
    bool hasModeStatus = false;
    int emitterCategory = 0;
    UatCallSignType callSignType = UatCallSignType::None;
    char callSign[9] = {};
    char squawk[5] = {};
    int emergency = 0, version = 0, sil = 0, mso = 0, nacP = 0, nacV = 0, nicBaro = 0;
    bool uatIn = false, esIn = false, raActive = false, ident = false, atcServices = false, magneticReference = false;

    // auxiliary state vector (payload types 1, 2, 5, 6)
    UatAltType secondaryAltType = UatAltType::None;
    int secondaryAltitudeFt = 0;
};

constexpr int kUatAppDataBytes = 424;

struct UatInfoFrame {
    int type = 0;                          // 0 FIS-B APDU, 1 developmental, 15 service status
    int offset = 0, length = 0;            // data of the information frame, within appData
    bool fisb = false;                     // type 0 with a complete APDU header
    bool aFlag = false, gFlag = false, pFlag = false, segmented = false;
    int productId = 0;
    int payloadOffset = 0, payloadLength = 0;   // product data, within appData
    int month = -1, day = -1, hours = -1, minutes = -1, seconds = -1;   // -1: not sent
};

struct UatUplink {
    bool positionValid = false;
    double lat = 0, lon = 0;
    bool utcCoupled = false, appDataValid = false;
    int slotId = 0, tisbSiteId = 0;
    uint8_t appData[kUatAppDataBytes] = {};
    std::vector<UatInfoFrame> frames;      // empty unless appDataValid
};

// `frame`: 18 bytes for payload type 0, 34 bytes for any other type.
void uatDecodeDownlink(const uint8_t* frame, UatDownlink& out);
// `frame`: the 432 data bytes of a ground uplink.
void uatDecodeUplink(const uint8_t* frame, UatUplink& out);

} // namespace dect2
