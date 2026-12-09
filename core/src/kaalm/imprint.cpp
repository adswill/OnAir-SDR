// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/imprint.h"
#include <algorithm>
#include <cmath>

namespace dect2::kaalm {

namespace {
// 5x7 glyphs of K, A, L (row 0 = top of the letter).
const char* const kGlyph[3][7] = {
    {"10001", "10010", "10100", "11000", "10100", "10010", "10001"},   // K
    {"01110", "10001", "10001", "11111", "10001", "10001", "10001"},   // A
    {"10000", "10000", "10000", "10000", "10000", "10000", "11111"},   // L
};
const int kWord[4] = {0, 1, 1, 2};   // K A A L
}  // namespace

Imprint::Imprint(const ImprintConfig& c) : cfg_(c) {
    for (int s = 0; s < 3; s++) per_[s] = std::max(windowSymbols(s) + 1, (int)std::lround(c.periodSec[s] * 48000.0 / 2304.0));
}

bool Imprint::pixel(int col, int row) {
    if (col < 0 || col >= kCols || row < 0 || row >= kRows) return false;
    const int li = col / 6, x = col % 6;
    return x < 5 && kGlyph[kWord[li]][row][x] == '1';
}

bool Imprint::overlapsExisting(int scale, int64_t a, int64_t b) const {
    for (int h = scale + 1; h < 3; h++) {
        const int64_t P = per_[h], Lw = windowSymbols(h);
        for (int64_t k = std::max<int64_t>(0, a / P - 1); k * P < b; k++)
            if (k * P < b && k * P + Lw > a && windowExists(h, k)) return true;
    }
    return false;
}

bool Imprint::windowExists(int scale, int64_t k) const {
    const int64_t a = k * per_[scale];
    return !overlapsExisting(scale, a, a + windowSymbols(scale));
}

Imprint::Where Imprint::locate(uint64_t g) const {
    for (int s = 2; s >= 0; s--) {
        const int64_t P = per_[s], k = (int64_t)g / P, off = (int64_t)g - k * P;
        if (off < windowSymbols(s) && windowExists(s, k)) return {s, (int)(off / cfg_.symPerCol[s])};
    }
    return {};
}

void Imprint::shape(uint64_t frame, int t, std::vector<cf>& X, const OfdmLayout& L) const {
    if (!cfg_.enabled || t < 1) return;
    const int K = L.cfg().numCarriers, perFrame = L.cfg().nSymbols + 1;
    const Where w = locate(frame * (uint64_t)perFrame + (uint64_t)t);
    if (w.scale < 0) return;
    const int k0 = (int)std::lround(K * (1 - cfg_.bandFraction) / 2), k1 = K - k0, width = k1 - k0;
    std::vector<uint8_t> dark(K, 0);
    int nd = 0, nb = 0;
    for (int k = k0; k < k1; k++) {
        if (L.isPilot(t - 1, k)) continue;
        dark[k] = pixel(w.col, (k - k0) * kRows / width) ? 1 : 2;   // 1 = dip, 2 = background
        (dark[k] == 1 ? nd : nb)++;
    }
    const float gd = std::pow(10.f, -cfg_.dipDb / 20.f);
    float gl = 1.f;
    if (nb > 0) {
        const float need = (float)(nd + nb - nd * gd * gd) / (float)nb;   // keeps the symbol's power constant
        gl = std::sqrt(std::min(need, std::pow(10.f, cfg_.liftCapDb / 10.f)));
    }
    for (int k = k0; k < k1; k++) {
        if (dark[k] == 1) X[k] *= gd;
        else if (dark[k] == 2) X[k] *= gl;
    }
}

}  // namespace dect2::kaalm
