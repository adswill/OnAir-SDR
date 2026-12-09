// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "stations_ui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace stationsui {

std::vector<int> cardOrder(const std::vector<kaalapp::StationView>& v) {
    std::vector<int> o(v.size());
    for (size_t i = 0; i < o.size(); i++) o[i] = (int)i;
    std::stable_sort(o.begin(), o.end(), [&](int a, int b) { return v[a].freqHz < v[b].freqHz; });
    return o;
}

std::string ellipsize(const std::string& text, float maxWidth, const std::function<float(const std::string&)>& measure) {
    if (measure(text) <= maxWidth) return text;
    auto cutAt = [&](size_t n) {   // the longest prefix of at most n bytes that ends on a character boundary
        while (n > 0 && n < text.size() && ((unsigned char)text[n] & 0xC0) == 0x80) n--;
        return text.substr(0, n);
    };
    size_t lo = 0, hi = text.size();   // largest n with measure(prefix + "...") <= maxWidth
    while (lo < hi) {
        const size_t mid = (lo + hi + 1) / 2;
        if (measure(cutAt(mid) + "...") <= maxWidth) lo = mid; else hi = mid - 1;
    }
    std::string s = cutAt(lo);
    while (!s.empty() && s.back() == ' ') s.pop_back();
    return s + "...";
}

double boxWidthHz(double bwHz) { return std::max(8e3, bwHz * 1.2); }

int hitStation(const std::vector<kaalapp::StationView>& v, double hz) {
    int best = -1;
    double bestD = 1e18;
    for (const auto& s : v) {
        const double d = std::fabs(hz - s.freqHz);
        if (d <= boxWidthHz(s.bwHz) / 2 && d < bestD) { best = s.id; bestD = d; }
    }
    return best;
}

int gridColumns(float availW, float cardW, float gap) { return std::max(1, (int)((availW + gap) / (cardW + gap))); }
int gridRows(int n, int cols) { return cols < 1 ? 0 : (n + cols - 1) / cols; }

float stripHeight(int n, float availW, float maxH) {
    const int rows = std::max(1, gridRows(n, gridColumns(availW, kCardW, kGap)));
    return std::min(maxH, rows * (kCardH + kGap) + kGap);
}

std::string freqText(double hz) {
    char b[32];
    snprintf(b, sizeof b, "%.3f MHz", hz / 1e6);
    return b;
}

int warmCount(const std::vector<kaalapp::StationView>& v) {
    int n = 0;
    for (const auto& s : v) if (s.warm) n++;
    return n;
}

}  // namespace stationsui
