// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "multi_settings.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace kaalapp {

void MultiSettings::sanitize() {
    multiMax = std::max(1, std::min(8, multiMax));
    if (!std::isfinite(multiRateMsps)) multiRateMsps = 1.024;
    multiRateMsps = std::max(0.25, std::min(2.4, multiRateMsps));
    for (char& c : lastCallsign) if (c == '\n' || c == '\r') c = ' ';
    if (lastCallsign.size() > 32) lastCallsign.resize(32);
}

void MultiSettings::appendText(std::string& out) const {
    std::ostringstream o;
    o.precision(10);
    o << "multi=" << (int)multi << "\nmultiauto=" << (int)multiAuto << "\nmultimax=" << multiMax << "\nmultirate=" << multiRateMsps
      << "\nmultimonitor=" << (int)multiMonitorAll << "\nlastcallsign=" << lastCallsign << "\n";
    out += o.str();
}

void MultiSettings::parse(const std::map<std::string, std::string>& kv) {
    auto num = [&](const char* k, double& v) {
        const auto it = kv.find(k);
        if (it == kv.end()) return;
        char* e = nullptr;
        const double d = strtod(it->second.c_str(), &e);
        if (e != it->second.c_str() && *e == 0) v = d;
    };
    auto flag = [&](const char* k, bool& v) { double d = v; num(k, d); v = d != 0; };
    flag("multi", multi); flag("multiauto", multiAuto); flag("multimonitor", multiMonitorAll);
    double d = multiMax; num("multimax", d); multiMax = (int)std::lround(d);
    num("multirate", multiRateMsps);
    if (const auto it = kv.find("lastcallsign"); it != kv.end()) lastCallsign = it->second;
    sanitize();
}

}  // namespace kaalapp
