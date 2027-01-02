// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Where every map starts while no location is set (adsbmap::startPlace): in the country of this computer's own region or time zone setting.
#include "adsb/adsb_map.h"
#include "ui/setup_logic.h"
#include <ctime>
#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {
std::string zoneName() {
    if (const char* e = getenv("TZ"); e && *e) return e[0] == ':' ? e + 1 : e;
#ifndef _WIN32
    char b[512];
    const ssize_t n = readlink("/etc/localtime", b, sizeof b);
    const std::string s(b, n > 0 ? (size_t)n : 0);
    if (const size_t at = s.find("zoneinfo/"); at != std::string::npos) return s.substr(at + 9);
#endif
    return {};
}
std::string regionCode() {
#ifdef _WIN32
    char b[8] = {};
    if (GetGeoInfoA(GetUserGeoID(GEOCLASS_NATION), GEO_ISO2, b, sizeof b, 0) > 0) return b;
#endif
    return {};
}
double utcHours() {
    std::time_t t = 86400 * 180;   // one fixed moment: only the hours to UTC are wanted
    std::tm g{};
#ifdef _WIN32
    gmtime_s(&g, &t);
#else
    gmtime_r(&t, &g);
#endif
    g.tm_isdst = 0;                // the same wall clock read as local standard time
    const std::time_t local = std::mktime(&g);
    return local == (std::time_t)-1 ? 0 : std::difftime(t, local) / 3600;
}
}  // namespace

namespace adsbmap {
StartPlace startPlace() {
    static const setup::MapStart p = setup::mapStart(regionCode(), zoneName(), utcHours());
    return {p.lat, p.lon};
}
}  // namespace adsbmap
