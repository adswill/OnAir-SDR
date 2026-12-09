// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M long-block quasi-cyclic LDPC family.
//
// Base matrix: 24 block columns, 24 * (1 - R) block rows, circulant size Z (block length n = 24 Z: Z = 96 .. 256 gives 2304 .. 6144
// bits). The parity part is a dual diagonal (one weight-3 column), so encoding is a few cyclic XORs. The information part is built
// by a progressive-edge-growth style search on the base graph: rows are chosen by lowest degree, circulant shifts are drawn from a
// seeded generator and rejected when they close a 4-cycle of the lifted graph. The matrix depends only on (rate, Z, seed), so the
// encoder and the decoder always agree. Decoder: layered normalised min-sum with early stop on a zero syndrome.
// LLR convention: positive = bit 0. Codeword layout: [k information bits][n - k parity bits].
#pragma once
#include <cstdint>
#include <vector>

namespace dect2::kaalm {

enum class LdpcRate { R13, R12, R23, R34 };

class LdpcLong {
public:
    explicit LdpcLong(LdpcRate rate, int Z = 192, uint32_t seed = 1);
    // Any rate kb / 24 (kb = information block columns, 1..22); same construction as the named rates.
    LdpcLong(int infoBlocks, int Z, uint32_t seed);
    int n() const { return nb_ * Z_; }
    int k() const { return kb_ * Z_; }
    int Z() const { return Z_; }
    double rate() const { return (double)kb_ / nb_; }
    // info: k() bits (0/1), cw: n() bits.
    void encode(const uint8_t* info, uint8_t* cw) const;
    bool checkSyndrome(const uint8_t* cw) const;
    struct Result { int iterations = 0; bool converged = false; };
    // llr: n() soft bits in, post: n() posterior LLRs out (may be null), hard: n() decided bits out (may be null).
    Result decode(const float* llr, float* post, uint8_t* hard, int maxIter = 50, float alpha = 0.8f) const;
    // 4-cycles in the base-matrix lift (0 for a clean construction), for tests.
    int fourCycles() const;
private:
    struct Entry { int col; int shift; };
    int nb_ = 24, mb_ = 0, kb_ = 0, Z_ = 0;
    std::vector<std::vector<Entry>> rows_;   // per block row
};

}  // namespace dect2::kaalm
