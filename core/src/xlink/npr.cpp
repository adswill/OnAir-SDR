// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NPR sync word (see npr.h). Modem parameters read from the Si4463 configuration arrays of the NPR-70 firmware (GPL-3, F4HDK): MODEM_DATA_RATE / MODEM_TX_NCO_MODE give the symbol rate,
// MODEM_FREQ_DEV the outer deviation (half the symbol rate), PREAMBLE_CONFIG 0x31 the standard preamble, SYNC_CONFIG 0x0A a 3-byte sync word in 4FSK; the mapping 00 -3, 01 -1, 11 +1, 10 +3 is
// MODEM_FSK4_MAP 0 of the EZRadioPRO API documentation.
#include "dect2/xlink/npr.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>

namespace dect2::xlink::npr {

using dect2::math::kPi;
const double kSymbolRates[5] = {50e3, 100e3, 180e3, 300e3, 500e3};

namespace {
const uint8_t kHash[16] = {0x33, 0x36, 0x39, 0x3C, 0x63, 0x66, 0x69, 0x6C, 0x93, 0x96, 0x99, 0x9C, 0xC3, 0xC6, 0xC9, 0xCC};
constexpr int kSps = 4;
int levelOf(int bitsPair) { switch (bitsPair & 3) { case 0: return -3; case 1: return -1; case 3: return 1; default: return 3; } }

// 12 symbols of the sync word in levels, -3 .. 3
void syncLevels(uint32_t w, int* lv) {
    for (int i = 0; i < 12; i++) lv[i] = levelOf((int)((w >> (22 - 2 * i)) & 3));
}

// The last 12 preamble symbols before a sync word alternate between the outer levels, and at least 11 of them are 0.55 .. 1.45 of the outer deviation
// from their mean. The two symbols of every pair are then 0.55 of it apart at least, all six pairs in the same direction, whatever the tuning offset: a
// necessary condition that takes a few operations per position, eight positions at a time. On noise less than one position in a hundred passes, and
// only those are looked at one by one.
constexpr float kOuter = (float)kPi / 2;        // two phase steps of 4 samples per symbol at half the symbol rate
constexpr float kPairMin = 0.55f * kOuter * 0.999f;
constexpr int kLookBlk = 512;                   // positions a round
constexpr int kPairSpan = 46;                   // samples read past the last position

// q[k] = the smallest of the six pair differences of position k, taken in the direction they share, for k < n; d[k + 1] + d[k + 2] is the first symbol.
// n: kLookBlk at most.
DECT2_SIMD_BODY void pairsBody(const float* d, float* q, int n) {
    float a[kLookBlk + 40], lo[kLookBlk + 32], hi[kLookBlk + 32];
    for (int k = 0; k < n + 40; k++) a[k] = (d[k + 1] + d[k + 2]) - (d[k + 5] + d[k + 6]);
    for (int k = 0; k < n + 32; k++) { const float x = a[k], y = a[k + 8]; lo[k] = x < y ? x : y; hi[k] = x > y ? x : y; }
    for (int k = 0; k < n; k++) {
        const float l0 = lo[k], l1 = lo[k + 16], l2 = lo[k + 32], h0 = hi[k], h1 = hi[k + 16], h2 = hi[k + 32];
        const float l = l0 < l1 ? l0 : l1, h = h0 > h1 ? h0 : h1;
        const float up = l < l2 ? l : l2, down = -(h > h2 ? h : h2);
        q[k] = up > down ? up : down;
    }
}
DECT2_AVX2_DISPATCH(void, pairs, (const float* d, float* q, int n), (d, q, n))
} // namespace

uint32_t syncWord(int net) { return 0x45u << 16 | 0xD2u << 8 | kHash[net & 15]; }

void SyncFinder::feed(const float* d, size_t n) {
    // the 16 patterns less their mean, and their energy: worked out once
    struct Pat { float q[12][16]; float ep[16]; };
    static const Pat pat = [] {
        Pat t{};
        for (int net = 0; net < 16; net++) {
            int lv[12];
            syncLevels(syncWord(net), lv);
            float p[12];
            for (int i = 0; i < 12; i++) p[i] = (float)lv[i];
            float pm = 0; for (int s = 0; s < 12; s++) pm += p[s]; pm /= 12;
            float ep = 0;
            for (int s = 0; s < 12; s++) { t.q[s][net] = p[s] - pm; ep += (p[s] - pm) * (p[s] - pm); }
            t.ep[net] = ep;
        }
        return t;
    }();
    h_.insert(h_.end(), d, d + n);
    constexpr int kPre = 16 * 4;                // preamble samples before the sync to check (4 samples per symbol * 16 symbols)
    constexpr int kSyncLen = 12 * kSps;
    constexpr size_t kMinLen = (size_t)(kPre + kSyncLen + 8);
    static_assert(kPre - 12 * kSps + kPairSpan < (int)kMinLen, "the first look reads inside the history");
    if (h_.size() < kMinLen) return;
    const size_t total = h_.size() - kMinLen + 1;                  // positions with enough samples behind them
    // the candidate found is final once no better one can come: 8 samples on
    auto settle = [&](int64_t at) { if (pend_.network >= 0 && at > pend_.atSample + 8) { if (cb_) cb_(pend_); last_ = pend_.atSample; pend_ = Hit{}; } };
    auto look = [&](size_t i) {
        const int64_t at = base_ + (int64_t)i + kPre;
        settle(at);
        if (at - last_ < 12 * kSps) return;
        const float* sy = h_.data() + i + (size_t)kPre;
        // the preamble before it: alternating, and with the outer deviation
        float x[12], mp = 0;
        for (int s = 0; s < 12; s++) { x[s] = sy[-kSps * (12 - s) + 1] + sy[-kSps * (12 - s) + 2]; mp += x[s]; }
        mp /= 12;
        int alt = 0, sized = 0;
        for (int s = 0; s < 12; s++) {
            const float y = x[s] - mp;
            if ((s & 1) ? y > 0 : y < 0) alt++;
            if (std::fabs(y) > 0.55f * kOuter && std::fabs(y) < 1.45f * kOuter) sized++;
        }
        if ((alt != 0 && alt != 12) || sized < 11) return;
        // symbol values with removed mean; take the middle two samples of each symbol
        float v[12], m = 0, en = 0;
        for (int s = 0; s < 12; s++) { v[s] = sy[s * kSps + 1] + sy[s * kSps + 2]; m += v[s]; }
        m /= 12;
        for (int s = 0; s < 12; s++) { v[s] -= m; en += v[s] * v[s]; }
        if (en < 1e-9f) return;
        float c[16] = {};
        for (int s = 0; s < 12; s++) for (int net = 0; net < 16; net++) c[net] += v[s] * pat.q[s][net];
        int bestN = -1; float bestC = 0;
        for (int net = 0; net < 16; net++) {
            const float nc = c[net] / std::sqrt(en * pat.ep[net]);
            if (nc > bestC) { bestC = nc; bestN = net; }
        }
        if (bestC < 0.93f || bestN < 0) return;
        if (bestC > pend_.metric) {
            pend_.rateIndex = rate_; pend_.network = bestN; pend_.metric = bestC; pend_.atSample = at;
            pend_.offsetHz = (double)mp / 2 / (2 * kPi) * (kSymbolRates[rate_] * kSps);
        }
    };
    float q[kLookBlk];
    int pass[kLookBlk];
    for (size_t from = 0; from < total; from += (size_t)kLookBlk) {
        const int m = (int)std::min((size_t)kLookBlk, total - from);
        pairs(h_.data() + from + (size_t)(kPre - 12 * kSps), q, m);
        int np = 0;
        for (int k = 0; k < m; k++) { pass[np] = k; np += q[k] >= kPairMin; }
        looked_ += np;
        for (int k = 0; k < np; k++) look(from + (size_t)pass[k]);
    }
    base_ += (int64_t)total;
    settle(base_ - 1 + kPre);
    h_.erase(h_.begin(), h_.begin() + (ptrdiff_t)total);
}

std::vector<cf32> txFrame(int rateIndex, int network, const std::vector<uint8_t>& payload, double sps) {
    (void)rateIndex;
    const int isps = (int)sps;
    std::vector<int> levels;
    for (int i = 0; i < 40; i++) levels.push_back((i & 1) ? -3 : 3);            // preamble, 2-level on the outer deviation
    const uint32_t w = syncWord(network);
    for (int i = 0; i < 12; i++) levels.push_back(levelOf((int)((w >> (22 - 2 * i)) & 3)));
    for (uint8_t b : payload) for (int i = 6; i >= 0; i -= 2) levels.push_back(levelOf((b >> i) & 3));
    // Gaussian pulse (BT 0.5) on the deviation, peak deviation (outer) = symbol rate / 2 (phase step = 2 pi f / fs)
    const double dev = 0.5;     // of the symbol rate
    std::vector<double> g((size_t)(4 * isps + 1));
    double s2 = 0;
    for (size_t i = 0; i < g.size(); i++) {
        const double t = ((double)i - 2.0 * isps) / isps;
        const double a = 0.5;
        const double sig = std::sqrt(std::log(2.0)) / (2 * kPi * a);
        g[i] = std::exp(-t * t / (2 * sig * sig));
        s2 += g[i];
    }
    for (double& v : g) v /= s2;
    std::vector<double> freq(levels.size() * (size_t)isps + g.size(), 0);
    for (size_t k = 0; k < levels.size(); k++) for (size_t j = 0; j < g.size(); j++) for (int r = 0; r < isps; r++) freq[k * (size_t)isps + (size_t)r + j] += levels[k] / 3.0 * dev * g[j];
    std::vector<cf32> out(freq.size());
    double ph = 0;
    for (size_t i = 0; i < freq.size(); i++) { ph += 2 * kPi * freq[i] / sps; out[i] = cf32((float)std::cos(ph), (float)std::sin(ph)); }
    return out;
}

} // namespace dect2::xlink::npr
