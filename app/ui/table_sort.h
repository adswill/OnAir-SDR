// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Natural (human/numeric) comparison and numeric ordering helpers for sortable scan result tables (#1156).
// No ImGui dependency so unit tests can exercise it directly.
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <string_view>

namespace tablesort {

// Returns <0 if a < b, 0 if equal, >0 if a > b.
// ASCII case-insensitive, comparing contiguous digit runs by numeric value (e.g. "Ch 2" < "Ch 10").
inline int naturalCompare(std::string_view a, std::string_view b) {
    size_t i = 0, j = 0;
    while (i < a.size() && j < b.size()) {
        const unsigned char ca = static_cast<unsigned char>(a[i]);
        const unsigned char cb = static_cast<unsigned char>(b[j]);
        if (std::isdigit(ca) && std::isdigit(cb)) {
            size_t ai = i, bj = j;
            while (ai < a.size() && std::isdigit(static_cast<unsigned char>(a[ai]))) ++ai;
            while (bj < b.size() && std::isdigit(static_cast<unsigned char>(b[bj]))) ++bj;
            // Strip leading zeros to compare magnitude without integer overflow.
            size_t az = i;
            while (az < ai && a[az] == '0') ++az;
            size_t bz = j;
            while (bz < bj && b[bz] == '0') ++bz;
            const size_t alen = ai - az;
            const size_t blen = bj - bz;
            if (alen != blen) return alen < blen ? -1 : 1;
            for (size_t k = 0; k < alen; ++k) {
                if (a[az + k] != b[bz + k]) return a[az + k] < b[bz + k] ? -1 : 1;
            }
            // Equal numeric value: prefer fewer leading zeros deterministically ("2" before "02").
            const size_t aRaw = ai - i;
            const size_t bRaw = bj - j;
            if (aRaw != bRaw) return aRaw < bRaw ? -1 : 1;
            i = ai;
            j = bj;
            continue;
        }
        const int la = std::tolower(ca);
        const int lb = std::tolower(cb);
        if (la != lb) return la < lb ? -1 : 1;
        ++i;
        ++j;
    }
    if (i == a.size() && j == b.size()) return 0;
    return i < a.size() ? 1 : -1;
}

// Numeric comparator treating NaN consistently as greater than finite values so strict weak ordering holds.
inline int compareNum(double a, double b) {
    const bool na = std::isnan(a);
    const bool nb = std::isnan(b);
    if (na || nb) return na == nb ? 0 : (na ? 1 : -1);
    return (a < b) ? -1 : (a > b ? 1 : 0);
}

inline int compareBool(bool a, bool b) {
    return (a == b) ? 0 : (a ? 1 : -1);
}

// Converts a three-way comparison result `cmp` into a weak-ordering boolean respecting `ascending`.
inline bool ordered(int cmp, bool ascending) {
    return ascending ? (cmp < 0) : (cmp > 0);
}

}  // namespace tablesort
