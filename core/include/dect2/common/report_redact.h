// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
// Takes network addresses and positions out of the text that goes into a problem report.
#include <cctype>
#include <string>

namespace dect2 {

namespace redact_detail {

inline bool alnum(char c) { return std::isalnum((unsigned char)c) != 0; }
inline bool digit(char c) { return std::isdigit((unsigned char)c) != 0; }
inline bool hex(char c) { return std::isxdigit((unsigned char)c) != 0; }

// Length of a dotted quad at s[i], or 0.
inline size_t ipv4At(const std::string& s, size_t i) {
    size_t p = i;
    for (int part = 0; part < 4; ++part) {
        if (part) {
            if (p >= s.size() || s[p] != '.') return 0;
            ++p;
        }
        int v = 0, n = 0;
        while (p < s.size() && digit(s[p]) && n < 4) v = v * 10 + (s[p++] - '0'), ++n;
        if (n < 1 || n > 3 || v > 255) return 0;
    }
    return p - i;
}

// t holds only hex digits, colons and dots.
inline bool isIpv6(const std::string& t) {
    std::string a = t;
    int tailGroups = 0;
    const size_t dot = a.find('.');
    if (dot != std::string::npos) {   // IPv4 written as the last two groups
        const size_t colon = a.rfind(':', dot);
        if (colon == std::string::npos || ipv4At(a, colon + 1) != a.size() - colon - 1) return false;
        a.erase(colon + 1);
        tailGroups = 2;
        if (a.size() < 2 || a[a.size() - 2] != ':') a.pop_back();
    }
    int groups = 0, len = 0, gaps = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i] == ':') {
            if (i + 1 < a.size() && a[i + 1] == ':') {
                ++gaps, ++i, len = 0;
                if (i + 1 < a.size() && a[i + 1] == ':') return false;
            } else {
                if (i == 0 || i + 1 == a.size()) return false;
                len = 0;
            }
        } else {
            if (++len > 4) return false;
            if (len == 1) ++groups;
        }
    }
    groups += tailGroups;
    if (groups == 0) return false;
    return gaps == 1 ? groups <= 7 : gaps == 0 && groups == 8;
}

inline std::string redactIps(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    size_t i = 0;
    while (i < s.size()) {
        const bool atStart = i == 0 || (!alnum(s[i - 1]) && s[i - 1] != '_' && s[i - 1] != '.');
        if (atStart && (hex(s[i]) || s[i] == ':')) {
            size_t end = i;
            int colons = 0;
            while (end < s.size() && (hex(s[end]) || s[end] == ':' || s[end] == '.')) colons += s[end++] == ':';
            const bool whole = end >= s.size() || (!alnum(s[end]) && s[end] != '_');
            size_t stop = end;
            while (stop > i && s[stop - 1] == '.') --stop;   // end of a sentence
            if (stop > i + 1 && s[stop - 1] == ':' && s[stop - 2] != ':') --stop;   // "address: text"
            if (colons >= 2 && whole) {
                const std::string t = s.substr(i, stop - i);
                if (isIpv6(t)) {
                    const bool loopback = t == "::1" || t.rfind("::ffff:127.", 0) == 0 ||
                                          t == "0:0:0:0:0:0:0:1";
                    out += loopback ? t : "<ip address>";
                    i = stop;
                    continue;
                }
            }
        }
        if (atStart && digit(s[i])) {
            const size_t n = ipv4At(s, i);
            const size_t e = i + n;
            const bool more = n && e < s.size() &&
                              (digit(s[e]) || (s[e] == '.' && e + 1 < s.size() && digit(s[e + 1])));
            if (n && !more) {
                const std::string t = s.substr(i, n);
                out += t.rfind("127.", 0) == 0 ? t : "<ip address>";
                i = e;
                continue;
            }
        }
        out += s[i++];
    }
    return out;
}

// Replaces the number at p with the marker and moves p past it. Without '=' or ':' before it, only a
// number with decimals counts. A number with a unit stuck to it ("12ms") is a latency, not a place.
inline bool redactNumber(std::string& s, size_t& p, bool assigned) {
    size_t q = p;
    if (q < s.size() && (s[q] == '+' || s[q] == '-')) ++q;
    const size_t first = q;
    while (q < s.size() && digit(s[q])) ++q;
    if (q == first) return false;
    bool decimals = false;
    if (q + 1 < s.size() && s[q] == '.' && digit(s[q + 1])) {
        decimals = true;
        for (++q; q < s.size() && digit(s[q]);) ++q;
    }
    if (!assigned && !decimals) return false;
    if (q < s.size() && alnum(s[q])) {
        const char c = s[q];
        const bool hemisphere = (c == 'N' || c == 'S' || c == 'E' || c == 'W') &&
                                (q + 1 >= s.size() || !alnum(s[q + 1]));
        if (!hemisphere) return false;
    }
    static const std::string mark = "<position>";
    s.replace(p, q - p, mark);
    p += mark.size();
    return true;
}

inline std::string redactPositions(std::string s) {
    static const char* const keys[] = {"latitude", "longitude", "lat/lon", "latlon", "lat", "lon", "lng"};
    std::string low = s;
    for (char& c : low) c = (char)std::tolower((unsigned char)c);
    for (size_t i = 0; i < s.size(); ++i) {
        // The key starts a word, or a capitalised part of a name such as "stationLat".
        const bool starts = i == 0 || !std::isalpha((unsigned char)s[i - 1]) ||
                            (std::isupper((unsigned char)s[i]) && std::islower((unsigned char)s[i - 1]));
        if (!starts) continue;
        size_t klen = 0;
        for (const char* k : keys) {
            const std::string key = k;
            if (low.compare(i, key.size(), key) == 0) {
                klen = key.size();
                break;
            }
        }
        if (!klen) continue;
        size_t p = i + klen;
        if (low.compare(p, 4, "_deg") == 0) p += 4;
        else if (s.compare(p, 3, "Deg") == 0) p += 3;
        if (p < s.size() && std::isalpha((unsigned char)s[p])) continue;
        bool assigned = false;
        while (p < s.size() && (s[p] == ' ' || s[p] == '\t' || s[p] == '"' || s[p] == '\'' || s[p] == '=' || s[p] == ':')) {
            assigned = assigned || s[p] == '=' || s[p] == ':';
            ++p;
        }
        if (!redactNumber(s, p, assigned)) continue;
        size_t q = p;   // a second value of a pair: "lat/lon: a, b"
        while (q < s.size() && (s[q] == ' ' || s[q] == ',' || s[q] == '/' || s[q] == 'N' || s[q] == 'S')) ++q;
        if (q > p) redactNumber(s, q, false);
        low = s;
        for (char& c : low) c = (char)std::tolower((unsigned char)c);
    }
    return s;
}

}  // namespace redact_detail

// IP addresses other than loopback become "<ip address>", latitude and longitude values "<position>".
inline std::string redactAddresses(const std::string& text) {
    return redact_detail::redactPositions(redact_detail::redactIps(text));
}

}  // namespace dect2
