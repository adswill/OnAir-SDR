// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// A "145.500000, 446.006250" list of single frequencies in MHz, as the fast scan's Lock and Prio buttons write it: find and take out one.
#pragma once
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <string>

namespace mhzlist {

// the same tolerance the hit tracker uses for a priority or locked frequency (2.5 kHz)
inline bool same(const std::string& item, double mhz) {
    char* e = nullptr;
    const double v = std::strtod(item.c_str(), &e);
    return e != item.c_str() && std::fabs(v - mhz) <= 0.0025;
}
inline bool contains(const std::string& text, double mhz) {
    std::stringstream ss(text);
    for (std::string it; std::getline(ss, it, ',');) if (same(it, mhz)) return true;
    return false;
}
inline std::string without(const std::string& text, double mhz) {
    std::stringstream ss(text);
    std::string out;
    for (std::string it; std::getline(ss, it, ',');) {
        if (same(it, mhz)) continue;
        const size_t a = it.find_first_not_of(' ');
        if (a == std::string::npos) continue;
        out += (out.empty() ? "" : ", ") + it.substr(a);
    }
    return out;
}

}  // namespace mhzlist
