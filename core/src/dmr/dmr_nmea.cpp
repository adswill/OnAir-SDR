// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Positions as plain text in DMR short-data messages: NMEA 0183 $--RMC / $--GGA sentences (public field tables) and the "LOCN" form
// (ETSI TS 102 361-3 short data carrying a text position).
#include "dect2/dmr/dmr_nmea.h"
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

namespace dect2 {
namespace {

// the whole field is a number (spaces and tabs may follow it)
bool wholeNumber(const std::string& s, double& v) {
    if (s.empty()) return false;
    char* end = nullptr;
    v = std::strtod(s.c_str(), &end);
    if (end == s.c_str()) return false;
    while (*end == ' ' || *end == '\t') end++;
    return *end == '\0' && std::isfinite(v);
}

// ddmm.mmmm (latitude) or dddmm.mmmm (longitude) with its hemisphere letter; false when it is not a valid coordinate
bool coordinate(const std::string& num, const std::string& hemi, bool isLat, double& deg) {
    double v = 0;
    if (!wholeNumber(num, v) || v < 0) return false;
    if (hemi.size() != 1) return false;
    const char h = hemi[0];
    if (isLat ? (h != 'N' && h != 'S') : (h != 'E' && h != 'W')) return false;
    const double d = std::floor(v / 100.0);
    const double minutes = v - d * 100.0;
    if (minutes < 0 || minutes >= 60.0) return false;
    if (d > (isLat ? 90.0 : 180.0)) return false;
    deg = d + minutes / 60.0;
    if (h == 'S' || h == 'W') deg = -deg;
    return true;
}

bool position(const std::string& la, const std::string& ns, const std::string& lo, const std::string& ew, DmrLocation& out) {
    double lat = 0, lon = 0;
    if (!coordinate(la, ns, true, lat) || !coordinate(lo, ew, false, lon)) return false;
    if (lat == 0.0 && lon == 0.0) return false;
    out.hasFix = true;
    out.lat = lat;
    out.lon = lon;
    return true;
}

bool isHex(char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); }
int hexVal(char c) { return c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10; }

// one sentence body (after the '$'); true when it is a valid fix
bool sentence(const std::string& body, DmrLocation& out) {
    if (body.size() < 5) return false;
    const std::string type = body.substr(2, 3);
    const bool rmc = type == "RMC", gga = type == "GGA";
    if (!rmc && !gga) return false;
    std::vector<std::string> f;
    std::string cur = "$";
    for (char c : body) {
        if (c == ',') { f.push_back(cur); cur.clear(); } else cur += c;
    }
    f.push_back(cur);
    DmrLocation loc;
    if (rmc) {
        if (f.size() < 9 || f[2] != "A") return false;
        if (!position(f[3], f[4], f[5], f[6], loc)) return false;
        double v = 0;
        if (wholeNumber(f[7], v)) { loc.hasSpeed = true; loc.speedMs = v * 0.514444; }
        if (wholeNumber(f[8], v)) { loc.hasHeading = true; loc.headingDeg = v; }
    } else {
        if (f.size() < 7) return false;
        double q = 0;
        if (!wholeNumber(f[6], q) || q != std::floor(q) || q < 1) return false;
        if (f[6].find('.') != std::string::npos) return false;
        if (!position(f[2], f[3], f[4], f[5], loc)) return false;
    }
    out = loc;
    return true;
}

}  // namespace

bool parseDmrNmea(const char* text, size_t size, DmrLocation& out) {
    if (!text || size < 6) return false;
    for (size_t i = 0; i < size; i++) {
        if (text[i] != '$') continue;
        size_t j = i + 1;
        while (j < size && text[j] != '*' && text[j] != '\r' && text[j] != '\n') j++;
        const std::string body(text + i + 1, j - (i + 1));
        if (j < size && text[j] == '*') {
            if (j + 2 >= size) continue;   // the two checksum digits must both be there
            if (!isHex(text[j + 1]) || !isHex(text[j + 2])) continue;
            unsigned x = 0;
            for (char c : body) x ^= (unsigned char)c;
            if ((unsigned)(hexVal(text[j + 1]) * 16 + hexVal(text[j + 2])) != x) continue;
        }
        if (sentence(body, out)) return true;
    }
    return false;
}

bool parseDmrLocn(const uint8_t* data, size_t size, DmrLocation& out) {
    if (!data || size < 21) return false;
    auto digits = [&](size_t at, size_t n) {
        for (size_t k = 0; k < n; k++) if (at + k >= size || data[at + k] < '0' || data[at + k] > '9') return false;
        return true;
    };
    // after the dot: 1 to 4 digits; returns the position after them (0: none)
    auto frac = [&](size_t at) {
        size_t n = 0;
        while (n < 4 && at + n < size && data[at + n] >= '0' && data[at + n] <= '9') n++;
        return n ? at + n : (size_t)0;
    };
    for (size_t i = 0; i < size; i++) {
        const char ns = (char)data[i];
        if (ns != 'N' && ns != 'S') continue;
        if (!digits(i + 1, 4) || data[i + 5] != '.') continue;
        const size_t a = frac(i + 6);
        if (!a || a >= size) continue;
        const char ew = (char)data[a];
        if (ew != 'E' && ew != 'W') continue;
        if (!digits(a + 1, 5) || a + 6 >= size || data[a + 6] != '.') continue;
        const size_t b = frac(a + 7);
        if (!b) continue;
        const std::string la((const char*)data + i + 1, a - (i + 1));
        const std::string lo((const char*)data + a + 1, b - (a + 1));
        DmrLocation loc;
        if (position(la, std::string(1, ns), lo, std::string(1, ew), loc)) { out = loc; return true; }
    }
    return false;
}

}  // namespace dect2
