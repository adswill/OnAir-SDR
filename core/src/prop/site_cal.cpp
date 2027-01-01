// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/prop/site_cal.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace dect2::prop {

ReadingFault readingFault(double predictedDb, double measuredDb) {
    if (!std::isfinite(predictedDb) || !std::isfinite(measuredDb) || measuredDb < 3) return ReadingFault::TooWeak;   // the noise decides, not the signal
    if (measuredDb > 45) return ReadingFault::TooStrong;                                                            // the receiver's own limit
    if (std::fabs(measuredDb - predictedDb) > 50) return ReadingFault::BeyondModel;                                 // another station, or wrong numbers
    return ReadingFault::None;
}

SiteFit fitSite(const std::vector<SiteReading>& v, double fMHz) {
    struct W { double d, w; };
    std::vector<W> a;
    double sum = 0;
    for (const SiteReading& r : v) {
        if (!(r.fMHz > 0) || !(fMHz > 0) || readingFault(r.predictedDb, r.measuredDb) != ReadingFault::None) continue;
        const double oct = std::fabs(std::log2(r.fMHz / fMHz));
        if (oct > 2) continue;
        a.push_back({r.measuredDb - r.predictedDb, std::exp(-oct)});
        sum += a.back().w;
    }
    SiteFit f;
    if (a.empty()) return f;
    const auto median = [&] {
        std::sort(a.begin(), a.end(), [](const W& x, const W& y) { return x.d < y.d; });
        double c = 0;
        for (size_t i = 0; i < a.size(); i++) {
            c += a[i].w;
            if (std::fabs(c - sum / 2) < 1e-9 * sum && i + 1 < a.size()) return 0.5 * (a[i].d + a[i + 1].d);
            if (c > sum / 2) return a[i].d;
        }
        return a.back().d;
    };
    constexpr double kPriorDb = 8;    // what the models miss at a place nobody measured
    const double m = median();
    f.used = (int)a.size();
    f.correctionDb = m * sum / (sum + 0.5);
    for (W& x : a) x.d = std::fabs(x.d - m);
    f.spreadDb = f.used < 3 ? kPriorDb : std::max(1.0, 1.4826 * median());
    return f;
}

std::string readingsToText(const std::vector<SiteReading>& v) {
    std::string out;
    for (const SiteReading& r : v) {
        char b[200];
        snprintf(b, sizeof b, "%.6f;%.2f;%.2f;%.3f;%.1f;%lld;", r.fMHz, r.predictedDb, r.measuredDb, r.km, r.bearing, r.unixSec);
        std::string l = r.label;
        std::replace_if(l.begin(), l.end(), [](char c) { return c == '|' || c == '\n' || c == '\r'; }, ' ');
        out += b + l + "|";
    }
    return out;
}

std::vector<SiteReading> readingsFromText(const std::string& s) {
    std::vector<SiteReading> v;
    std::stringstream in(s);
    for (std::string line; std::getline(in, line, '|');) {
        SiteReading r;
        int n = 0;
        if (std::sscanf(line.c_str(), "%lf;%lf;%lf;%lf;%lf;%lld;%n", &r.fMHz, &r.predictedDb, &r.measuredDb, &r.km, &r.bearing, &r.unixSec, &n) != 6 || n <= 0) continue;
        if (!(r.fMHz > 0) || !std::isfinite(r.fMHz + r.predictedDb + r.measuredDb + r.km + r.bearing)) continue;
        r.label = line.substr((size_t)n);
        v.push_back(std::move(r));
    }
    return v;
}

} // namespace dect2::prop
