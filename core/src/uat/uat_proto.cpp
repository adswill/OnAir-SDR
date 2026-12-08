// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// UAT protocol layer: maps decoded UAT messages (uat_msg.h) into UatTelemetry types.
#include "dect2/uat/uat_proto.h"
#include "dect2/uat/uat_twgo.h"
#include "dect2/uat/uat_fisb_view.h"
#include "dect2/adsb/adsb_msg.h"
#include "dect2/uat/uat_msg.h"
#include "dect2/uat/uat_frame.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "dect2/common/str.h"

namespace dect2 {

namespace {

std::string hexOf(const uint8_t* d, int n) { return dect2::str::toHex(d, n > 0 ? (size_t)n : 0); }

void fillAircraft(const UatDownlink& m, UatAircraft& ac) {
    ac.icao = m.address;
    if (m.callSignType == UatCallSignType::CallSign) ac.callsign = m.callSign;
    if (m.callSignType == UatCallSignType::Squawk) { ac.hasSquawk = true; ac.squawk = std::atoi(m.squawk); }
    if (m.positionValid) { ac.hasPos = true; ac.lat = m.lat; ac.lon = m.lon; }
    if (m.altType == UatAltType::Barometric) { ac.hasAlt = true; ac.altFt = m.altitudeFt; }
    if (m.altType == UatAltType::Geometric) { ac.hasGeoAlt = true; ac.geoAltFt = m.altitudeFt; }
    if (m.speedValid) { ac.hasSpeed = true; ac.speedKt = m.speedKt; }
    if (m.angleType != UatAngleType::None) { ac.hasHeading = true; ac.headingDeg = (float)m.angleDeg; }
    if (m.vertRateFpm) { ac.hasVrate = true; ac.vrateFpm = m.vertRateFpm; }
    ac.ground = m.airGround == UatAirGround::Ground;
    ac.nic = m.nic;
    ac.tisb = m.isTisb();
}

} // namespace

std::string uatFisbProductName(uint16_t productId) {
    switch (productId) {
    case 0: return "METAR";
    case 1: return "TAF";
    case 2: return "NEXRAD";
    case 8: return "AIRMET";
    case 10: return "SIGMET";
    case 12: return "GAIRMET";
    case 413: return "Winds aloft";
    default: {
        char b[32];
        snprintf(b, sizeof b, "FIS-B %u", productId);
        return b;
    }
    }
}

std::string uatRawLine(const UatRawFrame& raw) {
    std::string s(raw.uplink ? "+" : "-");
    s += hexOf(raw.data, raw.dataBytes);
    s += ';';
    if (raw.rsErrors > 0) s += "rs=" + std::to_string(raw.rsErrors) + ';';
    return s;
}

bool uatDecodeFrame(const UatRawFrame& raw, UatDecoded& out) {
    out = UatDecoded();
    out.hex = hexOf(raw.data, raw.dataBytes);
    uint8_t frame[UAT_UPLINK_FRAME_BYTES] = {};
    if (raw.dataBytes > 0) std::memcpy(frame, raw.data, std::min((size_t)raw.dataBytes, sizeof frame));
    if (raw.uplink) {
        UatUplink up;
        uatDecodeUplink(frame, up);
        if (!up.appDataValid) {
            out.kind = UatDecoded::Kind::Other;
            out.summary = "UAT uplink (no application data)";
            return true;
        }
        for (const UatInfoFrame& fr : up.frames) {
            if (!fr.fisb) continue;
            const uint16_t id = (uint16_t)fr.productId;
            const uint8_t* data = up.appData + fr.payloadOffset;
            const size_t len = (size_t)fr.payloadLength;
            if (id == 63 || id == 64) uatNexradDecode(id, data, len, out.nexrad);
            if (out.kind == UatDecoded::Kind::Fisb) continue;   // the text of the first product stands for the frame
            out.kind = UatDecoded::Kind::Fisb;
            out.fisb.productId = id;
            out.fisb.title = uatFisbProductName(id);
            out.fisb.text = uatFisbPayloadText(id, data, len);
            if (id >= 8 && id <= 16) {
                std::string tw;
                if (uatTwgoDecode(id, data, len, tw, out.overlays)) out.fisb.text = tw;
            }
            out.fisb.timeSec = raw.timeSec;
            out.summary = out.fisb.title;
            if (!out.fisb.text.empty()) out.summary += ": " + out.fisb.text.substr(0, 120);
        }
        if (out.kind == UatDecoded::Kind::Fisb) return true;
        out.kind = UatDecoded::Kind::Other;
        out.summary = "UAT uplink application data";
        return true;
    }

    const bool shortFrame = (frame[0] >> 3) == 0;
    const int mdbType = (frame[0] >> 3) & 0x1f;
    if (mdbType == 0 || mdbType == 1) {
        UatDownlink msg;
        uatDecodeDownlink(frame, msg);
        fillAircraft(msg, out.ac);
        out.kind = out.ac.tisb ? UatDecoded::Kind::Tisb : UatDecoded::Kind::Adsb;
        char b[160];
        if (out.ac.hasPos && out.ac.hasAlt)
            snprintf(b, sizeof b, "%s %06X %.4f %.4f %d ft", out.ac.tisb ? "TIS-B" : "UAT ADS-B", out.ac.icao, out.ac.lat, out.ac.lon, out.ac.altFt);
        else if (!out.ac.callsign.empty())
            snprintf(b, sizeof b, "%s %06X %s", out.ac.tisb ? "TIS-B" : "UAT ADS-B", out.ac.icao, out.ac.callsign.c_str());
        else
            snprintf(b, sizeof b, "%s %06X type %d", out.ac.tisb ? "TIS-B" : "UAT ADS-B", out.ac.icao, mdbType);
        out.summary = b;
        return true;
    }

    out.kind = UatDecoded::Kind::Other;
    char b[80];
    snprintf(b, sizeof b, "UAT MDB type %d (%s frame)", mdbType, shortFrame ? "short" : "long");
    out.summary = b;
    return true;
}

} // namespace dect2
