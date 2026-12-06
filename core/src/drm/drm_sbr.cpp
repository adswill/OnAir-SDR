// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM SBR, first part: the reversed bit reader, the CRC-8, the sbr_header and the frequency band tables (MPEG-4 Audio 4.6.18.3.2, DRM ES 201 980 5.4.2).
#include "drm_sbr.h"
#include "dect2/drm/drm_fec.h"
#include <algorithm>
#include <cmath>

namespace dect2 { namespace drm { namespace sbr {

int ReverseBits::bit(size_t i) const {
    if (i >= total_) return 0;
    const size_t p = total_ - 1 - i;
    return (d_[p >> 3] >> (7 - (p & 7))) & 1;
}

uint32_t ReverseBits::get(int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) {
        if (pos_ >= total_) { bad_ = true; v <<= 1; continue; }
        v = (v << 1) | (uint32_t)bit(pos_);
        pos_++;
    }
    return v;
}

bool parseHeader(ReverseBits& in, Header& h) {
    h = Header();
    h.ampRes = (int)in.get(1);
    h.startFreq = (int)in.get(4);
    h.stopFreq = (int)in.get(4);
    h.xoverBand = (int)in.get(3);
    in.get(2);                                   // reserved
    const int extra1 = (int)in.get(1), extra2 = (int)in.get(1);
    if (extra1) { h.freqScale = (int)in.get(2); h.alterScale = (int)in.get(1); h.noiseBands = (int)in.get(2); }
    if (extra2) { h.limiterBands = (int)in.get(2); h.limiterGains = (int)in.get(2); h.interpolFreq = (int)in.get(1); h.smoothingMode = (int)in.get(1); }
    return !in.bad();
}

bool crcOk(const uint8_t* frame, int lenBytes, size_t dataBits) {
    ReverseBits in(frame, lenBytes);
    const uint32_t want = in.get(8);
    if (in.bad() || in.left() < dataBits) return false;
    std::vector<uint8_t> b(dataBits);
    for (size_t i = 0; i < dataBits; i++) b[i] = (uint8_t)in.bit(8 + i);
    return crc8(b.data(), b.size()) == want;
}

namespace {

// Band borders between a and b in n bands with a constant ratio (the standard's "bands in a geometric progression": each border is rounded from
// a * (b/a)^(i/n) and the widths are the differences); out gets the n widths
void geometricWidths(int a, int b, int n, std::vector<int>& out) {
    out.assign((size_t)n, 0);
    int prev = a;
    for (int i = 1; i <= n; i++) {
        const int cur = (int)std::lround((double)a * std::pow((double)b / (double)a, (double)i / (double)n));
        out[(size_t)(i - 1)] = cur - prev;
        prev = cur;
    }
}

// a band table from start k and widths
std::vector<int> cumulate(int k, const std::vector<int>& w) {
    std::vector<int> t{k};
    for (int x : w) { k += x; t.push_back(k); }
    return t;
}

} // namespace

bool makeTables(int fs, const Header& h, Tables& t) {
    t = Tables();
    static const int8_t kOffset[6][16] = {
        {-8, -7, -6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 6, 7},
        {-5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 6, 7, 9, 11, 13},
        {-5, -3, -2, -1, 0, 1, 2, 3, 4, 5, 6, 7, 9, 11, 13, 16},
        {-6, -4, -2, -1, 0, 1, 2, 3, 4, 5, 6, 7, 9, 11, 13, 16},
        {-4, -2, -1, 0, 1, 2, 3, 4, 5, 6, 7, 9, 11, 13, 16, 20},
        {-2, -1, 0, 1, 2, 3, 4, 5, 6, 7, 9, 11, 13, 16, 20, 24}};
    int row;
    if (fs == 16000) row = 0; else if (fs == 22050) row = 1; else if (fs == 24000) row = 2; else if (fs == 32000) row = 3;
    else if (fs == 44100 || fs == 48000 || fs == 64000) row = 4; else if (fs >= 88200) row = 5; else return false;
    const int temp = fs < 32000 ? 3000 : fs < 64000 ? 4000 : 5000;
    const int startMin = ((temp << 7) + fs / 2) / fs, stopMin = ((temp << 8) + fs / 2) / fs;
    t.k0 = startMin + kOffset[row][h.startFreq & 15];
    if (h.stopFreq < 14) {
        std::vector<int> w; geometricWidths(stopMin, 64, 13, w);
        std::sort(w.begin(), w.end());
        t.k2 = stopMin;
        for (int i = 0; i < h.stopFreq; i++) t.k2 += w[(size_t)i];
    } else if (h.stopFreq == 14) t.k2 = 2 * t.k0;
    else t.k2 = 3 * t.k0;
    t.k2 = std::min(64, t.k2);
    const int maxBands = fs <= 32000 ? 48 : fs == 44100 ? 35 : 32;
    if (t.k0 < 1 || t.k2 <= t.k0 || t.k2 - t.k0 > maxBands) return false;

    if (h.freqScale == 0) {
        const int dk = h.alterScale + 1;
        const int n = ((t.k2 - t.k0 + (dk & 2)) >> dk) << 1;
        if (n < 1) return false;
        std::vector<int> w((size_t)n, dk);
        const int diff = t.k2 - t.k0 - n * dk;
        if (diff < 0) { w[0]--; if (diff < -1) w[1]--; } else if (diff > 0) w[(size_t)n - 1]++;
        t.master = cumulate(t.k0, w);
    } else {
        const int bands = 7 - h.freqScale;                // bands per octave / 2 (freq_scale 1, 2, 3 -> 12, 10, 8 per octave)
        const double warp = h.alterScale ? 1.3 : 1.0;
        const bool two = 49 * t.k2 > 110 * t.k0;
        const int k1 = two ? 2 * t.k0 : t.k2;
        const int n0 = 2 * (int)std::lround((double)bands * std::log2((double)k1 / (double)t.k0));
        if (n0 <= 0) return false;
        std::vector<int> w0; geometricWidths(t.k0, k1, n0, w0);
        std::sort(w0.begin(), w0.end());
        std::vector<int> w = w0;
        if (two) {
            const int n1 = 2 * (int)std::lround((double)bands * std::log2((double)t.k2 / (double)k1) / warp);
            if (n1 <= 0) return false;
            std::vector<int> w1; geometricWidths(k1, t.k2, n1, w1);
            std::sort(w1.begin(), w1.end());
            if (w1[0] < w0.back()) {                      // the upper region must not start narrower than the lower one ends: move bands over
                const int change = std::min(w0.back() - w1[0], (w1.back() - w1[0]) / 2);
                w1[0] += change; w1.back() -= change;
            }
            w.insert(w.end(), w1.begin(), w1.end());
        }
        t.master = cumulate(t.k0, w);
    }
    const int nMaster = (int)t.master.size() - 1;
    if (h.xoverBand > nMaster) return false;
    t.nHigh = nMaster - h.xoverBand;
    t.high.assign(t.master.begin() + h.xoverBand, t.master.end());
    t.nLow = t.nHigh - t.nHigh / 2;
    t.low.assign((size_t)t.nLow + 1, 0);
    t.low[0] = t.high[0];
    for (int i = 1; i <= t.nLow; i++) t.low[(size_t)i] = t.high[(size_t)(t.nHigh & 1 ? 2 * i - 1 : 2 * i)];
    t.kx = t.high[0]; t.M = t.high.back() - t.high[0];
    if (t.kx > 32 || t.M < 1) return false;
    t.nNoise = h.noiseBands == 0 ? 1 : std::max(1, (int)std::lround((double)h.noiseBands * std::log2((double)t.k2 / (double)t.kx)));
    if (t.nNoise > 5) return false;
    t.noise.assign((size_t)t.nNoise + 1, 0);
    t.noise[0] = t.low[0];
    int idx = 0;
    for (int k = 1; k <= t.nNoise; k++) { idx += (t.nLow - idx) / (t.nNoise + 1 - k); t.noise[(size_t)k] = t.low[(size_t)idx]; }
    return true;
}

}}} // namespace dect2::drm::sbr
