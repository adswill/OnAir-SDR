// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The LDPC codes of the NAVDAT data stream. The other decoders of the tree are tied to one block size (360 for DVB and ATSC 3.0, 127 for DTMB) and
// to accumulator parity; these 24 codes have blocks of 8 to 175 with WiMAX-like parity, so they get a small layered decoder of their own.
#include "dect2/navdat/navdat_defs.h"
#include "dect2/dsp/minsum_corr.h"
#include "navdat_tables.h"
#include <algorithm>
#include <cmath>

namespace dect2::navdat {

LdpcCode::LdpcCode(int n, int k) {
    const LdpcBase* b = nullptr;
    for (const LdpcBase& c : kLdpcBases) if (c.n == n && c.k == k) b = &c;
    if (!b) return;
    n_ = n; k_ = k; rows_ = b->rows; cols_ = b->cols; L_ = b->L;
    pad_ = (cols_ - rows_) * L_ - k; punct_ = rows_ * L_ - (n - k);
    row_.resize((size_t)rows_);
    int at = 0;
    for (int r = 0; r < rows_; r++) {
        for (int c = 0; c < cols_; c++) {
            const int s = b->m[r * cols_ + c];
            if (s >= 0) { row_[(size_t)r].push_back({c, s, at}); at += L_; }
        }
        maxDeg_ = std::max(maxDeg_, (int)row_[(size_t)r].size());
    }
    v_.resize((size_t)(cols_ * L_)); r_.resize((size_t)at); q_.resize((size_t)(maxDeg_ * L_));
    m1_.resize((size_t)L_); m2_.resize((size_t)L_); sgn_.resize((size_t)L_);
}

// H x = 0. The first four rows give the first parity block alone when they are added up (its two neighbours with equal turns cancel, a plain one
// is left); after that every row has one unknown block, and it stands unturned.
void LdpcCode::encode(const uint8_t* info, uint8_t* word) const {
    const int kb = cols_ - rows_, L = L_;
    std::vector<uint8_t> x((size_t)(cols_ * L), 0), s((size_t)L);
    std::copy(info, info + k_, x.begin());
    auto addRow = [&](int r, int skip) {
        for (const Edge& e : row_[(size_t)r]) {
            if (e.col == skip) continue;
            const uint8_t* c = &x[(size_t)(e.col * L)];
            for (int i = 0; i < L; i++) s[(size_t)i] ^= c[(i + e.shift) % L];
        }
    };
    for (int r = 0; r < 4; r++) addRow(r, -1);
    std::copy(s.begin(), s.end(), x.begin() + kb * L);
    for (int r = 0; r < rows_; r++) {
        if (r == 3) continue;                              // holds by itself
        const int c = kb + r + (r < 3 ? 1 : 0);
        std::fill(s.begin(), s.end(), (uint8_t)0);
        addRow(r, c);
        std::copy(s.begin(), s.end(), x.begin() + c * L);
    }
    std::copy(info, info + k_, word);
    std::copy(x.begin() + kb * L, x.begin() + kb * L + (n_ - k_), word + k_);
}

bool LdpcCode::checks() const {
    const int L = L_;
    int32_t p[256];
    for (const auto& row : row_) {
        std::fill(p, p + L, 0);
        for (const Edge& e : row) {
            const float* c = &v_[(size_t)(e.col * L)];
            const int a = L - e.shift;
            for (int i = 0; i < a; i++) p[i] ^= c[i + e.shift] < 0.f;
            for (int i = a; i < L; i++) p[i] ^= c[i - a] < 0.f;
        }
        int32_t bad = 0;
        for (int i = 0; i < L; i++) bad |= p[i];
        if (bad) return false;
    }
    return true;
}

bool LdpcCode::decode(const float* llr, uint8_t* info, int maxIter, int* iters) {
    const int L = L_, kb = (cols_ - rows_) * L;
    std::copy(llr, llr + k_, v_.begin());
    std::fill(v_.begin() + k_, v_.begin() + kb, 200.f);                                  // the padding is known
    std::copy(llr + k_, llr + n_, v_.begin() + kb);
    std::fill(v_.begin() + kb + (n_ - k_), v_.end(), 0.f);                               // the punctured parity is not
    std::fill(r_.begin(), r_.end(), 0.f);
    bool ok = false;
    int it = 0;
    for (; it < maxIter; it++) {
        if (it && (ok = checks())) break;
        for (const auto& row : row_) {
            float *m1 = m1_.data(), *m2 = m2_.data();
            int32_t* sg = sgn_.data();
            std::fill(m1, m1 + L, 1e9f); std::fill(m2, m2 + L, 1e9f); std::fill(sg, sg + L, 0);
            for (size_t j = 0; j < row.size(); j++) {
                const Edge& e = row[j];
                const float *c = &v_[(size_t)(e.col * L)], *old = &r_[(size_t)e.at];
                float* q = &q_[j * (size_t)L];
                std::copy(c + e.shift, c + L, q);
                std::copy(c, c + e.shift, q + L - e.shift);
                for (int i = 0; i < L; i++) {
                    const float x = q[i] - old[i], a = std::fabs(x);
                    q[i] = x;
                    sg[i] ^= x < 0.f;
                    m2[i] = std::min(m2[i], std::max(a, m1[i]));
                    m1[i] = std::min(m1[i], a);
                }
            }
            for (size_t j = 0; j < row.size(); j++) {
                const Edge& e = row[j];
                float *c = &v_[(size_t)(e.col * L)], *old = &r_[(size_t)e.at], *q = &q_[j * (size_t)L];
                for (int i = 0; i < L; i++) {
                    const float mag = 0.9f * (std::fabs(q[i]) == m1[i] ? m2[i] : boxMin1(m1[i], m2[i]));
                    const float m = (sg[i] ^ (int32_t)(q[i] < 0.f)) ? -mag : mag;
                    old[i] = m;
                    q[i] = std::clamp(q[i] + m, -1000.f, 1000.f);
                }
                std::copy(q, q + L - e.shift, c + e.shift);
                std::copy(q + L - e.shift, q + L, c);
            }
        }
    }
    if (!ok) ok = checks();
    if (iters) *iters = it;
    for (int i = 0; i < k_; i++) info[i] = v_[(size_t)i] < 0.f;
    return ok;
}

// Tables 25 and 26; the packet lengths are those of Table 28
DataCoding dataCoding(const Mis& m) {
    static const int t[3][4][3] = {   // n, k at rate 1/2, k at rate 3/4; the widths in the order of the MIS
        {{304, 152, 228}, {1386, 693, 1040}, {2450, 1225, 1838}, {5120, 2560, 3840}},
        {{210, 105, 158}, {1200, 600, 900}, {2170, 1085, 1628}, {4598, 2299, 3449}},
        {{142, 71, 107}, {940, 470, 705}, {1738, 869, 1304}, {3714, 1857, 2786}}};
    static const int16_t bytes[3][4][6] = {   // 4-QAM 1/2, 3/4, 16-QAM 1/2, 3/4, 64-QAM 1/2, 3/4
        {{114, 114, 114, 114, 114, 171}, {693, 260, 693, 260, 2079, 390}, {1225, 919, 1225, 919, 3675, 2757}, {320, 480, 640, 960, 960, 1440}},
        {{105, 158, 210, 158, 315, 237}, {150, 225, 300, 225, 450, 675}, {1085, 407, 1085, 814, 3255, 1221}, {2299, 3449, 2299, 3449, 2299, 3449}},
        {{142, 107, 142, 107, 213, 321}, {235, 705, 235, 1410, 705, 2115}, {869, 326, 869, 326, 2607, 489}, {1857, 1393, 1857, 1393, 1857, 1393}}};
    const int mo = std::min<int>((int)m.mode, 2), w = (int)m.width & 3, q = std::clamp(m.qam / 2, 1, 3);
    DataCoding d;
    d.n = t[mo][w][0]; d.k = t[mo][w][m.rate34 ? 2 : 1];
    d.blocks = q;
    d.packetBytes = bytes[mo][w][2 * (q - 1) + (m.rate34 ? 1 : 0)];
    d.packetBlocks = d.packetBytes * 8 / d.k;
    return d;
}

} // namespace dect2::navdat
