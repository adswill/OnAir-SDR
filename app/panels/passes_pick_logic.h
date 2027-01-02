// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The Passes window (#983): which satellites the pass list and "take every listed pass" use, the satellites followed by hand (more than one),
// and whether a pass saves its IQ recording.
#pragma once
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

namespace passpick {

inline bool contains(const std::vector<int>& v, int norad) { return std::find(v.begin(), v.end(), norad) != v.end(); }

// A satellite's passes are listed (and taken by "take every listed pass") when "only the ticked satellites" is off, when it is ticked in the
// satellite list, or when nothing is ticked at all (an empty choice would hide every pass).
inline bool listedSat(bool onlyTicked, const std::vector<int>& ticked, int norad) {
    return !onlyTicked || ticked.empty() || contains(ticked, norad);
}

// Adds the satellite to the followed ones, or takes it away when it is there already. True when it is followed afterwards.
inline bool toggle(std::vector<int>& v, int norad) {
    if (norad <= 0) return false;
    const auto it = std::find(v.begin(), v.end(), norad);
    if (it != v.end()) { v.erase(it); return false; }
    v.push_back(norad);
    return true;
}

// "25544,57166": NORAD numbers in a setting; anything that is not a positive number and repeats are dropped
inline std::string encode(const std::vector<int>& v) {
    std::string s;
    for (int n : v) { if (!s.empty()) s += ","; s += std::to_string(n); }
    return s;
}
inline std::vector<int> decode(const std::string& s) {
    std::vector<int> v;
    std::stringstream ss(s);
    for (std::string it; std::getline(ss, it, ',');) {
        char* e = nullptr;
        const long n = std::strtol(it.c_str(), &e, 10);
        if (e != it.c_str() && *e == 0 && n > 0 && n < 10000000 && !contains(v, (int)n)) v.push_back((int)n);
    }
    return v;
}

// A pass followed by hand keeps its own "Auto record IQ" switch; an armed pass or one taken by itself saves the IQ recording only while
// "Save the IQ recording" is on (on by default; off, the pass is still tuned, followed and decoded).
inline bool recordIq(bool followedByHand, bool autoRecord, bool recordArmed) { return followedByHand ? autoRecord : recordArmed; }

// The followed satellites by name for the Advanced page: "ISS, METEOR-M2 3"; a satellite whose name is not known shows its NORAD number.
template <class NameOf> std::string names(const std::vector<int>& v, NameOf nameOf) {
    std::string s;
    for (int n : v) {
        std::string nm = nameOf(n);
        if (nm.empty()) nm = "#" + std::to_string(n);
        if (!s.empty()) s += ", ";
        s += nm;
    }
    return s;
}

// Persistent per-satellite downlink choice (#1136).
struct SavedLink {
    int norad = 0;
    double hz = 0;
    int family = 0;
};

inline bool validSavedLink(const SavedLink& s) {
    return s.norad > 0 && s.norad < 10000000 && std::isfinite(s.hz) && s.hz > 0.0 && s.family >= 0;
}

inline void setSavedLink(std::vector<SavedLink>& v, int norad, double hz, int family) {
    if (norad <= 0 || norad >= 10000000 || !std::isfinite(hz) || !(hz > 0.0) || family < 0) return;
    for (SavedLink& s : v) {
        if (s.norad == norad) {
            s.hz = hz;
            s.family = family;
            return;
        }
    }
    v.push_back({norad, hz, family});
}

inline std::string encodeLinks(const std::vector<SavedLink>& v) {
    std::string out;
    for (const SavedLink& s : v) {
        if (!validSavedLink(s)) continue;
        char b[96];
        std::snprintf(b, sizeof b, "%d|%.1f|%d", s.norad, s.hz, s.family);
        if (!out.empty()) out += ';';
        out += b;
    }
    return out;
}

inline std::vector<SavedLink> decodeLinks(const std::string& text) {
    std::vector<SavedLink> out;
    std::stringstream ss(text);
    for (std::string item; std::getline(ss, item, ';');) {
        if (item.empty()) continue;
        if (std::count(item.begin(), item.end(), '|') != 2) continue;
        std::stringstream fields(item);
        std::string sNorad, sHz, sFam;
        if (!std::getline(fields, sNorad, '|') || !std::getline(fields, sHz, '|') || !std::getline(fields, sFam, '|')) continue;
        char* e1 = nullptr; char* e2 = nullptr; char* e3 = nullptr;
        errno = 0;
        const long long norad = std::strtoll(sNorad.c_str(), &e1, 10);
        if (errno != 0 || e1 == sNorad.c_str() || *e1 != 0 || norad <= 0 || norad >= 10000000) continue;
        errno = 0;
        const double hz = std::strtod(sHz.c_str(), &e2);
        if (errno != 0 || e2 == sHz.c_str() || *e2 != 0 || !std::isfinite(hz) || !(hz > 0.0)) continue;
        errno = 0;
        const long long family = std::strtoll(sFam.c_str(), &e3, 10);
        if (errno != 0 || e3 == sFam.c_str() || *e3 != 0 || family < 0 || family > 1000000000LL) continue;
        setSavedLink(out, (int)norad, hz, (int)family);
    }
    return out;
}

// Match saved link first by (family, hz within 1 kHz), then fallback to hz within 1 kHz.
template <class Links>
inline int findSavedLinkIndex(const std::vector<SavedLink>& saved, int norad, const Links& links) {
    for (const SavedLink& s : saved) {
        if (s.norad != norad) continue;
        for (int i = 0; i < (int)links.size(); ++i) {
            if (links[i].family == s.family && std::abs(links[i].hz - s.hz) < 1000.0) return i;
        }
        for (int i = 0; i < (int)links.size(); ++i) {
            if (std::abs(links[i].hz - s.hz) < 1000.0) return i;
        }
        return -1;
    }
    return -1;
}

}  // namespace passpick
