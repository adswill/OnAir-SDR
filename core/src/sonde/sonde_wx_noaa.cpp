// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NOAA GFS winds from NOMADS for the landing predictor, see dect2/sonde/sonde_wx_noaa.h.
#include "dect2/sonde/sonde_wx_noaa.h"
#include "dect2/common/timecompat.h"
#include "dect2/dsp/scalar_math.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

namespace dect2 {
namespace sondepred {

namespace {
double wrap180(double d) { d = std::fmod(d, 360.0); if (d > 180) d -= 360; if (d <= -180) d += 360; return d; }
}  // namespace

std::string nomadsUrl(const std::vector<std::pair<double, double>>& pts, double unixT, double nowUnix, int runBackH, const std::string& base) {
    const double run = std::floor((nowUnix - 4.5 * 3600.0) / 21600.0) * 21600.0 - runBackH * 3600.0;
    int fh = (int)std::lround((unixT - run) / 10800.0) * 3;
    fh = std::max(0, std::min(384, fh));
    struct tm g; gmTime((time_t)run, &g);
    // the box: latitudes plain, longitudes around the first point (0..360) so a set that spans the date line does not become 360 wide
    double la0 = 90, la1 = -90, lo0 = 0, lo1 = 0, first = 0;
    for (size_t i = 0; i < pts.size(); i++) {
        const double lat = pts[i].first, lon = dsp::wrap360(pts[i].second);
        if (i == 0) { first = lon; lo0 = lo1 = lon; }
        const double l = first + wrap180(lon - first);
        la0 = std::min(la0, lat); la1 = std::max(la1, lat); lo0 = std::min(lo0, l); lo1 = std::max(lo1, l);
    }
    if (pts.empty()) { la0 = la1 = 0; }
    la0 = std::max(-90.0, la0 - 0.5); la1 = std::min(90.0, la1 + 0.5);
    // points on both sides of 0 E: NOMADS takes one box in 0..360, so the box becomes the whole 0..360 band of those latitudes (one request,
    // about 1 MB for a degree of latitude, simpler than two requests)
    const bool crosses = !pts.empty() && (lo0 < 0.0 || lo1 > 360.0);
    lo0 -= 0.5; lo1 += 0.5;
    lo0 = std::max(lo0, first - 5.0); lo1 = std::min(lo1, first + 5.0);   // never wider than 10 degrees
    lo0 = std::max(lo0, 0.0); lo1 = std::min(lo1, 360.0);                  // stays on the first point's side of the 0 / 360 line
    if (crosses) { lo0 = 0.0; lo1 = 360.0; }
    char b[256];
    std::string u = base;
    std::snprintf(b, sizeof b, "/cgi-bin/filter_gfs_0p25.pl?dir=/gfs.%04d%02d%02d/%02d/atmos&file=gfs.t%02dz.pgrb2.0p25.f%03d", g.tm_year + 1900, g.tm_mon + 1,
                  g.tm_mday, g.tm_hour, g.tm_hour, fh);
    u += b;
    u += "&var_UGRD=on&var_VGRD=on&var_HGT=on";
    for (int l : openMeteoLevelsHpa()) { std::snprintf(b, sizeof b, "&lev_%d_mb=on", l); u += b; }
    std::snprintf(b, sizeof b, "&subregion=&leftlon=%.2f&rightlon=%.2f&toplat=%.2f&bottomlat=%.2f", lo0, lo1, la1, la0);
    u += b;
    return u;
}

bool gribToForecast(const std::vector<grib2::Field>& f, const std::vector<std::pair<double, double>>& pts, ForecastWinds& out, std::string& err) {
    out = ForecastWinds(); out.source = "NOAA GFS";
    if (f.empty()) { err = "not a GRIB2 file"; return false; }
    if (pts.empty()) { err = "no points to read the forecast at"; return false; }
    struct Trio { const grib2::Field *u = nullptr, *v = nullptr, *z = nullptr; };
    std::map<long long, Trio> lev;   // Pa
    for (const auto& x : f) {
        if (x.discipline != 0 || x.levelType != 100 || x.nx <= 0 || x.ny <= 0 || x.v.size() != (size_t)x.nx * (size_t)x.ny) continue;
        Trio& t = lev[std::llround(x.levelValue)];
        if (x.category == 2 && x.number == 2) t.u = &x;
        else if (x.category == 2 && x.number == 3) t.v = &x;
        else if (x.category == 3 && x.number == 5) t.z = &x;
    }
    // The nearest node. False when the point lies more than 1.5 cells outside the grid (it was not in the downloaded box): such a point gets
    // no column rather than the edge node 20 to 40 km away. The longitude offset is taken around the grid's own centre so that a grid
    // that crosses 0 / 360 or 180 (a global one too) is read right.
    auto node = [](const grib2::Field& g, double lat, double lon, int& i, int& j) {
        double fi = 0, fj = 0;
        if (g.nx > 1) { const double half = 0.5 * (g.nx - 1) * g.dLon; fi = (wrap180(lon - g.lon1 - half) + half) / g.dLon; }
        if (g.ny > 1) fj = (lat - g.lat1) / g.dLat;
        if (!std::isfinite(fi) || !std::isfinite(fj) || fi < -1.5 || fi > g.nx - 1 + 1.5 || fj < -1.5 || fj > g.ny - 1 + 1.5) return false;
        i = std::max(0, std::min(g.nx - 1, (int)std::lround(fi))); j = std::max(0, std::min(g.ny - 1, (int)std::lround(fj)));
        return true;
    };
    std::vector<std::pair<int, int>> seen;
    for (const auto& p : pts) {
        ForecastWinds::Column c;
        std::vector<ForecastWinds::Level> L;
        double t = 0; bool haveT = false; int ni = 0, nj = 0;
        for (const auto& kv : lev) {
            const Trio& t3 = kv.second;
            if (!t3.u || !t3.v || !t3.z) continue;
            int i, j;
            if (!node(*t3.z, p.first, p.second, i, j)) continue;
            if (!haveT) {
                ni = i; nj = j; haveT = true;
                t = t3.z->refUnix + t3.z->fcstHours * 3600.0;
                c.lat = t3.z->lat1 + j * t3.z->dLat; c.lon = wrap180(t3.z->lon1 + i * t3.z->dLon);
            }
            ForecastWinds::Level lv;
            const size_t k = (size_t)j * (size_t)t3.z->nx + (size_t)i;
            int iu, ju, iv, jv;
            if (!node(*t3.u, p.first, p.second, iu, ju) || !node(*t3.v, p.first, p.second, iv, jv)) continue;
            lv.zM = t3.z->v[k];
            lv.ve = t3.u->v[(size_t)ju * (size_t)t3.u->nx + (size_t)iu];
            lv.vn = t3.v->v[(size_t)jv * (size_t)t3.v->nx + (size_t)iv];
            if (!std::isfinite(lv.zM) || !std::isfinite(lv.ve) || !std::isfinite(lv.vn)) continue;
            L.push_back(lv);
        }
        if (L.size() < 2) continue;
        std::sort(L.begin(), L.end(), [](const ForecastWinds::Level& a, const ForecastWinds::Level& b) { return a.zM < b.zM; });
        bool dup = false;
        for (const auto& s : seen) if (s.first == ni && s.second == nj) dup = true;
        if (dup) continue;
        seen.push_back({ni, nj});
        c.times.push_back(t); c.levels.push_back(L);
        out.cols.push_back(c);
    }
    if (out.cols.empty()) { err = "the NOAA answer has no level with heights and both wind components"; return false; }
    return true;
}

}  // namespace sondepred
}  // namespace dect2
