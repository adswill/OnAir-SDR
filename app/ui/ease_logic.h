// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Small decisions behind the "ease of use" hints: when a pass starts, where a geostationary satellite stands, which HF band to
// start on, what antenna a mode wants. Plain functions, no ImGui and no App, so tests/app/test_ease.cpp can call them.
// The hints only inform; nothing here switches a mode off.
#pragma once

#include "dect2/specan/geo_look.h"
#include "i18n/i18n.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#ifndef N_
#define N_(s) s
#endif

namespace ease {

// ---- passes -----------------------------------------------------------------------------------------------------------------

inline std::string durationText(double sec) {
    if (sec < 90) return "1 min";
    const long m = std::lround(sec / 60.0);
    char t[48];
    if (m < 90) { std::snprintf(t, sizeof t, "%ld min", m); return t; }
    std::snprintf(t, sizeof t, "%ld h %02ld min", m / 60, m % 60);
    return t;
}

inline std::string passLine(const std::string& name, const std::string& aosText, double peakDeg, double secToAos, double secToLos) {
    char t[320];
    if (secToAos <= 0)
        std::snprintf(t, sizeof t, "Overhead now: %s, peak %.0f deg, sets in %s", name.c_str(), peakDeg,
                      durationText(secToLos > 0 ? secToLos : 0).c_str());
    else
        std::snprintf(t, sizeof t, "Next pass: %s at %s, %.0f deg, in %s", name.c_str(), aosText.c_str(), peakDeg,
                      durationText(secToAos).c_str());
    return t;
}

// ---- geostationary satellites -----------------------------------------------------------------------------------------------

struct GeoSat { const char* name; double lonE; };
struct GeoView { const char* name; double azDeg, elDeg, skewDeg; bool above; };

// Polarisation skew of a linear LNB, in degrees, for a satellite at east longitude satLonE seen from (lat, lon).
inline double lnbSkewDeg(double lat, double lon, double satLonE) {
    const double kPi = 3.14159265358979323846;
    double d = satLonE - lon;
    while (d > 180) d -= 360;
    while (d < -180) d += 360;
    if (std::fabs(lat) < 0.5) return 90;
    return -std::atan(std::sin(d * kPi / 180) / std::tan(lat * kPi / 180)) * 180 / kPi;
}

inline GeoView geoView(double lat, double lon, const GeoSat& s) {
    const dect2::GeoLookAngle g = dect2::geoLookAngle(lat, lon, s.lonE);
    return GeoView{s.name, g.azimuthDeg, g.elevationDeg, lnbSkewDeg(lat, lon, s.lonE), g.elevationDeg > 0};
}

inline const char* compassName(double az) {
    static const char* const kNames[8] = {N_("north"), N_("north-east"), N_("east"), N_("south-east"),
                                          N_("south"), N_("south-west"), N_("west"), N_("north-west")};
    const int i = (int)std::floor(std::fmod(az + 22.5 + 360.0, 360.0) / 45.0) % 8;
    return kNames[i];
}

inline std::vector<GeoSat> geoSatsOf(int family) {
    switch (family) {
    case 60:  return {{"GOES-19", -75.2}, {"GOES-18", -137.0}};
    case 80: case 265: return {{"Elektro-L 76E", 76.0}, {"Elektro-L 14.5W", -14.5}, {"Elektro-L 165.8E", 165.8}};
    case 230: case 231: return {{"GK-2A", 128.2}};
    case 232: case 233: return {{"FY-4A", 104.7}, {"FY-4B", 105.0}};
    case 234: return {{"FY-2G", 105.0}, {"FY-2H", 79.0}};
    case 53:  return {{"QO-100", 25.9}};
    case 154: return {{"BS (Japan)", 110.0}};
    case 6: case 144:
        return {{"Astra 19.2E", 19.2}, {"Hotbird 13E", 13.0}, {"Eutelsat 16E", 16.0}, {"Astra 23.5E", 23.5},
                {"Astra 28.2E", 28.2}, {"Eutelsat 9E", 9.0}, {"Thor 0.8W", -0.8}, {"Galaxy 97W", -97.0}};
    case 17: case 18: case 208: case 245:
        return {{"Alphasat 25E", 25.0}, {"Inmarsat-4 F3 98W", -98.0}, {"Inmarsat-3 F5 54W", -54.0}, {"Inmarsat-6 F1 83.5E", 83.5}};
    default: return {};
    }
}

inline bool geoNeedsSkew(int family) { return family == 6 || family == 144 || family == 53 || family == 154; }

inline std::string geoLine(const GeoView& v, bool withSkew) {
    char t[256];
    if (!v.above) {
        std::snprintf(t, sizeof t, tr("%s: below your horizon (%.1f deg)"), v.name, v.elDeg);
        return t;
    }
    std::snprintf(t, sizeof t, tr("%s: %s %.0f deg, %.1f deg up"), v.name, tr(compassName(v.azDeg)), v.azDeg, v.elDeg);
    std::string out = t;
    if (withSkew) {
        std::snprintf(t, sizeof t, tr(", LNB skew %+.0f deg"), v.skewDeg);
        out += t;
    }
    return out;
}

inline int geoBest(const std::vector<GeoView>& views) {
    int best = -1;
    for (int i = 0; i < (int)views.size(); i++)
        if (best < 0 || views[i].elDeg > views[best].elDeg) best = i;
    return best;
}

// ---- first start ------------------------------------------------------------------------------------------------------------

struct FirstIn { bool done = false, realRadio = false, emptyList = false, atDefaultFreq = false, recording = false, transmitting = false, busy = false; };

inline bool firstScanWanted(const FirstIn& in) {
    return !in.done && in.realRadio && in.emptyList && in.atDefaultFreq && !in.recording && !in.transmitting && !in.busy;
}

struct SvcPick { int id, lcn; bool radio; };

inline int pickFirstService(const std::vector<SvcPick>& list) {
    int best = -1;
    long bestKey = 0;
    for (int i = 0; i < (int)list.size(); i++) {
        const SvcPick& s = list[i];
        if (s.id < 0) continue;
        const int cls = s.radio ? (s.lcn > 0 ? 2 : 3) : (s.lcn > 0 ? 0 : 1);
        const long number = s.lcn > 0 ? s.lcn : s.id;
        const long key = cls * 1000000000L + number;
        if (best < 0 || key < bestKey) { best = i; bestKey = key; }
    }
    return best;
}

inline int strongestIdx(const std::vector<float>& snr) {
    int best = -1;
    for (int i = 0; i < (int)snr.size(); i++)
        if (best < 0 || snr[i] > snr[best]) best = i;
    return best;
}

// ---- HF bands ---------------------------------------------------------------------------------------------------------------

struct HfBand { const char* name; double mhz; };

// The last (highest) band at or under 0.85 of the maximum usable frequency; the lowest when none fits; -1 for an empty list.
inline int pickHfBand(const std::vector<HfBand>& bands, double mufMhz) {
    if (bands.empty()) return -1;
    int pick = 0;
    for (int i = 0; i < (int)bands.size(); i++)
        if (bands[i].mhz <= 0.85 * mufMhz) pick = i;
    return pick;
}

inline std::vector<HfBand> hfBandsOf(const char* modeName) {
    if (!modeName) return {};
    const std::string m = modeName;
    auto mk = [](std::initializer_list<double> f, bool no12m) {
        static const char* const kNames[8] = {"80 m", "40 m", "30 m", "20 m", "17 m", "15 m", "12 m", "10 m"};
        std::vector<HfBand> v;
        int i = 0;
        for (double x : f) {
            int slot = i++;
            if (no12m && slot >= 6) slot++;     // the list skips 12 m
            v.push_back({kNames[slot], x});
        }
        return v;
    };
    if (m == "FT8")  return mk({3.573, 7.074, 10.136, 14.074, 18.100, 21.074, 24.915, 28.074}, false);
    if (m == "FT4")  return mk({3.575, 7.0475, 10.140, 14.080, 18.104, 21.140, 24.919, 28.180}, false);
    if (m == "WSPR") return mk({3.5686, 7.0386, 10.1387, 14.0956, 18.1046, 21.0946, 24.9246, 28.1246}, false);
    if (m == "JS8Call") return mk({3.578, 7.078, 10.130, 14.078, 18.104, 21.078, 24.922, 28.078}, false);
    if (m == "PSK31") return mk({3.580, 7.070, 10.141, 14.070, 18.100, 21.070, 28.120}, true);
    if (m == "RTTY") return {{"80 m", 3.590}, {"40 m", 7.045}, {"20 m", 14.085}, {"15 m", 21.085}, {"10 m", 28.085}};
    if (m == "CW")   return mk({3.560, 7.030, 10.116, 14.060, 18.086, 21.060, 24.906, 28.060}, false);
    return {};
}

inline std::string hfBandSay(const HfBand& chosen, const HfBand& original) {
    if (chosen.mhz >= original.mhz - 0.5) return "";
    return std::string(chosen.name) + ": " + original.name + " is closed now";
}

// ---- antennas ---------------------------------------------------------------------------------------------------------------

struct AntennaNeed { std::string text; double mhz = 0; };

// Replaces the first "%.2f" or "%.0f" of a translated text by a number. The translation is never used as a printf format.
inline std::string fillNumber(const std::string& text, const std::string& number) {
    size_t at = text.find("%.2f");
    if (at == std::string::npos) at = text.find("%.0f");
    if (at == std::string::npos) return text;
    return text.substr(0, at) + number + text.substr(at + 4);
}

inline AntennaNeed antennaNeed(const std::string& modeName, double mhz) {
    struct Row { const char* mode; const char* text; };
    static const Row kRows[] = {
        {"ADS-B", N_("a 1090 MHz collinear or ground plane, outside and high")},
        {"UAT", N_("a 978 MHz vertical, outside and high")},
        {"Mode S uplink", N_("a 1030 MHz vertical")},
        {"Mode A/C", N_("a 1090 MHz collinear or ground plane")},
        {"GNSS", N_("an active patch antenna with antenna power, open sky")},
        {"SBAS", N_("an active patch antenna with antenna power, open sky")},
        {"Meteor-M LRPT", N_("a 137 MHz V-dipole or QFH, right-hand circular")},
        {"NOAA APT", N_("a 137 MHz V-dipole or QFH")},
        {"Argos", N_("a 466 MHz vertical, open sky")},
        {"QO-100", N_("a 60 cm dish or larger with a Ku LNB")},
        {"DVB-S/S2", N_("a dish with a universal LNB")},
        {"ISDB-S (BS)", N_("a 45 cm dish with an LNB")},
        {"Inmarsat-C", N_("an L-band patch aimed at the satellite")},
        {"Inmarsat Aero", N_("an L-band patch aimed at the satellite")},
        {"Inmarsat BGAN", N_("an L-band patch aimed at the satellite")},
        {"Iridium", N_("an L-band patch with open sky")},
        {"NFC / RFID 13.56 MHz", N_("a loop within a few centimetres of the reader")},
        {"Time signals", N_("a loop or long wire, far from electronics")},
        {"e-Czas (225 kHz, Poland)", N_("a loop or long wire")},
        {"Sferics (lightning)", N_("a long wire or large loop")},
        {"Lightning position (network)", N_("a long wire or large loop")},
        {"GOES HRIT", N_("a dish of 80 cm or larger with a 1.7 GHz LNA")},
        {"Elektro-L", N_("a dish of 80 cm or larger with a 1.7 GHz LNA")},
        {"GK-2A LRIT", N_("a dish of 80 cm or larger with a 1.7 GHz LNA")},
        {"FY-4 LRIT", N_("a dish of 80 cm or larger with a 1.7 GHz LNA")},
        {"GK-2A HRIT", N_("a dish of 1.2 m or larger with a 1.7 GHz LNA")},
        {"FY-2 S-VISSR", N_("a dish of 1.2 m or larger with a 1.7 GHz LNA")},
        {"HRPT / AHRPT", N_("a tracked dish with a 1.7 GHz LNA")},
        {"NOAA HRPT", N_("a tracked dish with a 1.7 GHz LNA")},
        {"Meteor HRPT", N_("a tracked dish with a 1.7 GHz LNA")},
        {"FY-3 AHRPT", N_("a tracked dish with a 1.7 GHz LNA")},
    };
    AntennaNeed n;
    n.mhz = mhz;
    for (const Row& r : kRows)
        if (modeName == r.mode) { n.text = tr(r.text); return n; }
    if (mhz <= 0) return n;
    if (mhz < 30) { n.text = tr(N_("a long wire or a loop")); return n; }
    const double cm = 7500.0 / mhz;
    char num[32];
    if (cm >= 100) {
        std::snprintf(num, sizeof num, "%.2f", cm / 100.0);
        n.text = fillNumber(tr(N_("a vertical or dipole, quarter wave %.2f m")), num);
    } else {
        std::snprintf(num, sizeof num, "%.0f", cm);
        n.text = fillNumber(tr(N_("a vertical or dipole, quarter wave %.0f cm")), num);
    }
    return n;
}

// stated: 0 whip, 1 dipole, 2 discone, 3 loop, 4 long wire, 5 none. Returns a translation key, "" when the antenna suits.
inline const char* antennaWarn(int stated, double mhz) {
    if (mhz <= 0) return "";
    switch (stated) {
    case 0:
        if (mhz > 1000) return N_("The small whip is poor above 1 GHz.");
        if (mhz < 30) return N_("The small whip is poor on short wave.");
        return "";
    case 1: return mhz > 2000 ? N_("A dipole is poor at this frequency.") : "";
    case 2:
        if (mhz < 25) return N_("A discone is poor below 25 MHz.");
        if (mhz > 1300) return N_("A discone is poor above 1.3 GHz.");
        return "";
    case 3: case 4: return mhz > 30 ? N_("Your HF antenna is poor at this frequency.") : "";
    case 5: return N_("Without an antenna almost nothing is heard.");
    default: return "";
    }
}

// ---- GNSS position and airband ----------------------------------------------------------------------------------------------

enum class GnssPos { None, UseIt, Offer };

inline GnssPos gnssPosAction(bool positionSet, double heldSec, double distKm) {
    if (heldSec < 15) return GnssPos::None;
    if (!positionSet) return GnssPos::UseIt;
    return distKm > 5 ? GnssPos::Offer : GnssPos::None;
}

// OurAirports frequency type codes, best first.
inline std::vector<std::string> listenTypes(double altFt, double distKm) {
    if (altFt < 3000 && distKm < 25) return {"TWR", "APP", "DEP", "CTAF", "GND"};
    if (altFt < 12000 && distKm < 80) return {"APP", "DEP", "ARR", "TWR"};
    return {"CTR", "CENTER", "ACC", "APP", "DEP", "TWR"};
}

}  // namespace ease
