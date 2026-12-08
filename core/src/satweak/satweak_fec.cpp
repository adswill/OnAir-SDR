// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/satweak/satweak_fec.h"
#include "dect2/common/bits.h"
#include "dect2/meteor/meteor_proto.h"
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <numeric>

namespace dect2::satweak {

namespace {
constexpr int kFrame = meteor::kCodedBytes * 8;
constexpr int kLead = 64, kTail = 32;
constexpr int kPenalty = 2500;   // against a known bit: more than two paths differ by, small enough for int16
enum : uint8_t { kFree, kZero, kOne, kSame, kDiffer };   // the information bit: free, 0, 1, equal to the one before, not equal

// per butterfly j and branch k (0: j -> 2j, 1: j+32 -> 2j, 2: j -> 2j+1, 3: j+32 -> 2j+1), as in hrpt::Viterbi
struct Tab {
    int16_t sa[4][32], sb[4][32], pen[5][2][32];
    Tab() {
        for (int j = 0; j < 32; j++) {
            for (int k = 0; k < 4; k++) {
                const unsigned r = (unsigned)(((j | ((k & 1) ? 32 : 0)) << 1 | k >> 1) & 0x7F);
                sa[k][j] = ::dect2::bits::parity(r & 0x4Fu) ? 1 : -1;
                sb[k][j] = ::dect2::bits::parity(r & 0x6Du) ? 1 : -1;
            }
            for (int c = 0; c < 5; c++)
                for (int u = 0; u < 2; u++) {
                    const int v = c >= kSame ? u ^ (j & 1) : u;
                    pen[c][u][j] = (int16_t)(c != kFree && v != ((c - 1) & 1) ? -kPenalty : 0);
                }
        }
    }
};
const Tab& tab() { static const Tab t; return t; }
}

// Max-log forward-backward over the block (the signs are the Viterbi decisions, the sizes their reliability)
void CaduRetry::map(int64_t from, int steps, const std::vector<uint8_t>& known) {
    const Tab& T = tab();
    alpha_.assign((size_t)(steps + 1) * 64, 0);
    llr_.assign((size_t)steps, 0);
    int16_t g[4][32];
    auto gammas = [&](int t) {
        const size_t i = (size_t)((from + t) & (kPairs - 1)) * 2;
        const int16_t A = ring_[i], B = ring_[i + 1];
        const uint8_t c = known[(size_t)t];
        for (int k = 0; k < 4; k++)
            for (int j = 0; j < 32; j++) g[k][j] = (int16_t)(T.sa[k][j] * A + T.sb[k][j] * B + T.pen[c][k >> 1][j]);
    };
    for (int t = 0; t < steps; t++) {
        gammas(t);
        const int16_t* m = &alpha_[(size_t)t * 64];
        int16_t* nm = &alpha_[(size_t)(t + 1) * 64];
        for (int j = 0; j < 32; j++) {
            nm[2 * j] = std::max((int16_t)(m[j] + g[0][j]), (int16_t)(m[j + 32] + g[1][j]));
            nm[2 * j + 1] = std::max((int16_t)(m[j] + g[2][j]), (int16_t)(m[j + 32] + g[3][j]));
        }
        const int16_t base = nm[0];
        for (int s = 0; s < 64; s++) nm[s] = (int16_t)(nm[s] - base);
    }
    int16_t beta[64] = {}, nb[64];
    for (int t = steps - 1; t >= 0; t--) {
        gammas(t);
        const int16_t* m = &alpha_[(size_t)t * 64];
        int best0 = -(1 << 30), best1 = -(1 << 30);
        for (int j = 0; j < 32; j++) {
            const int e = beta[2 * j], o = beta[2 * j + 1];
            best0 = std::max(best0, std::max(m[j] + g[0][j] + e, m[j + 32] + g[1][j] + e));
            best1 = std::max(best1, std::max(m[j] + g[2][j] + o, m[j + 32] + g[3][j] + o));
            nb[j] = (int16_t)std::max(e + g[0][j], o + g[2][j]);
            nb[j + 32] = (int16_t)std::max(e + g[1][j], o + g[3][j]);
        }
        llr_[(size_t)t] = best1 - best0;
        const int16_t base = nb[0];
        for (int s = 0; s < 64; s++) beta[s] = (int16_t)(nb[s] - base);
    }
}

int CaduRetry::decode(const uint8_t frame[1020], uint8_t vcdu[892], bool dual, int64_t endBit, bool inv, bool nrzm) {
    static const std::vector<uint8_t> pn = [] { std::vector<uint8_t> v(meteor::kCodedBytes, 0); meteor::pnXor(v.data(), v.size()); return v; }();
    uint8_t cw[4][255];
    bool ok[4];
    int total = 0;
    good_ = 0;
    for (int k = 0; k < 4; k++) {
        for (int i = 0; i < 255; i++) cw[k][i] = (uint8_t)(frame[i * 4 + k] ^ pn[(size_t)(i * 4 + k)]);
        const int e = meteor::rsDecode(cw[k], dual);
        ok[k] = e >= 0;
        if (ok[k]) { good_++; total += e; }
    }
    credit_ = std::min(24.0, credit_ + perFrame_);

    const int64_t first = endBit - kFrame;                                  // the frame's first bit
    const int64_t from = std::max<int64_t>(0, first - 32 - kLead);
    const int64_t to = std::min<int64_t>(n_, endBit + 32 + kTail);
    const bool stored = first >= 32 && to >= endBit && n_ - from <= kPairs;
    std::vector<uint8_t> known, rel(255);
    for (int it = 0; it < 4 && good_ < 4 && stored && credit_ >= 1; it++) {
        credit_ -= 1;
        const int steps = (int)(to - from);
        known.assign((size_t)steps, kFree);
        auto hold = [&](int64_t bit, int v) {                               // bit: place in the decoder output
            if (bit >= from && bit < to) known[(size_t)(bit - from)] = (uint8_t)((nrzm ? kSame : kZero) + (v ^ (inv ? 1 : 0)));
        };
        for (int i = 0; i < 32; i++) {
            const int v = (int)(meteor::kAsm >> (31 - i) & 1);
            hold(first - 32 + i, v);
            hold(endBit + i, v);
        }
        for (int k = 0; k < 4; k++) {
            if (!ok[k]) continue;
            for (int i = 0; i < 255; i++) {
                const int p = i * 4 + k, byte = cw[k][i] ^ pn[(size_t)p];
                for (int b = 0; b < 8; b++) hold(first + p * 8 + b, byte >> (7 - b) & 1);
            }
        }
        map(from, steps, known);
        bool gained = false;
        for (int k = 0; k < 4; k++) {
            if (ok[k]) continue;
            for (int i = 0; i < 255; i++) {
                const int p = i * 4 + k;
                int byte = 0, worst = 1 << 30;
                for (int b = 0; b < 8; b++) {
                    const size_t t = (size_t)(first - from) + (size_t)(p * 8 + b);
                    int u = llr_[t] > 0, w = std::abs(llr_[t]);
                    if (nrzm) { u ^= (int)(llr_[t - 1] > 0); w = std::min(w, std::abs(llr_[t - 1])); }
                    byte = byte << 1 | (u ^ (inv ? 1 : 0));
                    worst = std::min(worst, w);
                }
                cw[k][i] = (uint8_t)(byte ^ pn[(size_t)p]);
                rel[(size_t)i] = (uint8_t)std::min(worst >> 2, 255);
            }
            int order[255];
            std::iota(order, order + 255, 0);
            std::stable_sort(order, order + 255, [&](int a, int b) { return rel[(size_t)a] < rel[(size_t)b]; });
            for (int ne = 0; ne <= 24 && !ok[k]; ne += 8) {
                uint8_t c[255];
                std::memcpy(c, cw[k], 255);
                const int e = meteor::rsDecode(c, dual, order, ne);
                if (e < 0) continue;
                std::memcpy(cw[k], c, 255);
                ok[k] = true; gained = true; good_++; total += e;
            }
        }
        if (!gained) break;
    }
    for (int k = 0; k < 4; k++)
        for (int i = 0; i < 223; i++) vcdu[i * 4 + k] = cw[k][i];
    return good_ == 4 ? total : -1;
}

} // namespace dect2::satweak
