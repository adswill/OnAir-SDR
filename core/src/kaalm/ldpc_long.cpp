// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/ldpc_long.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace dect2::kaalm {

namespace {
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 0x1234567ull) {}
    uint32_t next() {
        s ^= s << 13; s ^= s >> 7; s ^= s << 17;
        return (uint32_t)(s >> 16);
    }
};
}  // namespace

LdpcLong::LdpcLong(LdpcRate rate, int Z, uint32_t seed)
    : LdpcLong(rate == LdpcRate::R13 ? 8 : rate == LdpcRate::R12 ? 12 : rate == LdpcRate::R23 ? 16 : 18, Z, seed) {}

LdpcLong::LdpcLong(int infoBlocks, int Z, uint32_t seed) : Z_(Z) {
    if (Z < 8) throw std::invalid_argument("ldpc Z");
    if (infoBlocks < 1 || infoBlocks > 22) throw std::invalid_argument("ldpc rate");
    kb_ = infoBlocks;
    mb_ = nb_ - kb_;
    const int dv = (kb_ <= 8) ? 4 : 3;
    std::vector<std::vector<int>> sh(mb_, std::vector<int>(nb_, -1));
    // parity part: column kb is weight 3 (shift 1, 0, 1), the others a dual diagonal of shift 0
    const int mid = mb_ / 2;
    sh[0][kb_] = 1; sh[mid][kb_] = 0; sh[mb_ - 1][kb_] = 1;
    for (int j = 1; j < mb_; j++) { sh[j - 1][kb_ + j] = 0; sh[j][kb_ + j] = 0; }

    auto makes4Cycle = [&](int r, int c, int s) {
        for (int c2 = 0; c2 < nb_; c2++) {
            if (c2 == c || sh[r][c2] < 0) continue;
            for (int r2 = 0; r2 < mb_; r2++) {
                if (r2 == r || sh[r2][c] < 0 || sh[r2][c2] < 0) continue;
                const int d = ((s - sh[r][c2] + sh[r2][c2] - sh[r2][c]) % Z_ + 2 * Z_) % Z_;
                if (d == 0) return true;
            }
        }
        return false;
    };
    std::vector<int> deg(mb_, 0);
    for (int r = 0; r < mb_; r++) for (int c = kb_; c < nb_; c++) if (sh[r][c] >= 0) deg[r]++;
    Rng rng(seed);
    for (int c = 0; c < kb_; c++) {
        for (int e = 0; e < dv; e++) {
            // rows not yet used by this column, lowest degree first (random tie break)
            std::vector<std::pair<uint32_t, int>> cand;
            for (int r = 0; r < mb_; r++)
                if (sh[r][c] < 0) cand.push_back({(uint32_t)deg[r] * 65536u + (rng.next() & 0xffff), r});
            std::sort(cand.begin(), cand.end());
            bool placed = false;
            int fallbackRow = cand.front().second, fallbackShift = (int)(rng.next() % Z_);
            for (const auto& pr : cand) {
                const int r = pr.second;
                for (int tries = 0; tries < 64; tries++) {
                    const int s = (int)(rng.next() % Z_);
                    if (!makes4Cycle(r, c, s)) { sh[r][c] = s; deg[r]++; placed = true; break; }
                }
                if (placed) break;
            }
            if (!placed) { sh[fallbackRow][c] = fallbackShift; deg[fallbackRow]++; }
        }
    }
    rows_.resize(mb_);
    for (int r = 0; r < mb_; r++)
        for (int c = 0; c < nb_; c++)
            if (sh[r][c] >= 0) rows_[r].push_back({c, sh[r][c]});
}

int LdpcLong::fourCycles() const {
    int bad = 0;
    for (int r = 0; r < mb_; r++)
        for (int r2 = r + 1; r2 < mb_; r2++)
            for (const Entry& a : rows_[r])
                for (const Entry& b : rows_[r])
                    if (a.col < b.col)
                        for (const Entry& a2 : rows_[r2])
                            if (a2.col == a.col)
                                for (const Entry& b2 : rows_[r2])
                                    if (b2.col == b.col && (((a.shift - b.shift + b2.shift - a2.shift) % Z_ + 2 * Z_) % Z_) == 0) bad++;
    return bad;
}

void LdpcLong::encode(const uint8_t* info, uint8_t* cw) const {
    const int Z = Z_;
    std::copy(info, info + k(), cw);
    std::vector<std::vector<uint8_t>> lam(mb_, std::vector<uint8_t>(Z, 0));
    for (int r = 0; r < mb_; r++)
        for (const Entry& e : rows_[r])
            if (e.col < kb_)
                for (int z = 0; z < Z; z++) lam[r][z] ^= info[e.col * Z + (z + e.shift) % Z] & 1;
    std::vector<std::vector<uint8_t>> p(mb_, std::vector<uint8_t>(Z, 0));
    for (int r = 0; r < mb_; r++) for (int z = 0; z < Z; z++) p[0][z] ^= lam[r][z];
    const int mid = mb_ / 2;
    for (int z = 0; z < Z; z++) p[1][z] = lam[0][z] ^ p[0][(z + 1) % Z];
    for (int r = 1; r + 1 < mb_; r++)
        for (int z = 0; z < Z; z++) p[r + 1][z] = lam[r][z] ^ p[r][z] ^ (r == mid ? p[0][z] : 0);
    for (int j = 0; j < mb_; j++) std::copy(p[j].begin(), p[j].end(), cw + (size_t)(kb_ + j) * Z);
}

bool LdpcLong::checkSyndrome(const uint8_t* cw) const {
    for (int r = 0; r < mb_; r++)
        for (int z = 0; z < Z_; z++) {
            int s = 0;
            for (const Entry& e : rows_[r]) s ^= cw[e.col * Z_ + (z + e.shift) % Z_] & 1;
            if (s) return false;
        }
    return true;
}

LdpcLong::Result LdpcLong::decode(const float* llr, float* post, uint8_t* hard, int maxIter, float alpha) const {
    const int Z = Z_, N = n();
    std::vector<float> L(llr, llr + N);
    std::vector<std::vector<float>> c2v(mb_);
    for (int r = 0; r < mb_; r++) c2v[r].assign(rows_[r].size() * (size_t)Z, 0.f);
    std::vector<uint8_t> hd(N);
    Result res;
    auto hardAndCheck = [&]() {
        for (int i = 0; i < N; i++) hd[i] = L[i] < 0 ? 1 : 0;
        return checkSyndrome(hd.data());
    };
    if (hardAndCheck()) res.converged = true;
    for (int it = 0; it < maxIter && !res.converged; it++) {
        res.iterations = it + 1;
        for (int r = 0; r < mb_; r++) {
            const std::vector<Entry>& ents = rows_[r];
            const size_t D = ents.size();
            for (int z = 0; z < Z; z++) {
                float t[32];
                int idx[32];
                float m1 = 1e30f, m2 = 1e30f;
                int im = -1, sgn = 0;
                for (size_t e = 0; e < D; e++) {
                    const int v = ents[e].col * Z + (z + ents[e].shift) % Z;
                    idx[e] = v;
                    t[e] = L[v] - c2v[r][e * Z + z];
                    const float a = std::fabs(t[e]);
                    if (t[e] < 0) sgn ^= 1;
                    if (a < m1) { m2 = m1; m1 = a; im = (int)e; } else if (a < m2) m2 = a;
                }
                for (size_t e = 0; e < D; e++) {
                    const float mag = alpha * ((int)e == im ? m2 : m1);
                    const int sg = sgn ^ (t[e] < 0 ? 1 : 0);
                    const float nv = sg ? -mag : mag;
                    c2v[r][e * Z + z] = nv;
                    L[idx[e]] = t[e] + nv;
                }
            }
        }
        if (hardAndCheck()) res.converged = true;
    }
    if (post) std::copy(L.begin(), L.end(), post);
    if (hard) { hardAndCheck(); std::copy(hd.begin(), hd.end(), hard); }
    return res;
}

}  // namespace dect2::kaalm
