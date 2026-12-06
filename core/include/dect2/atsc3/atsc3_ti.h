// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATSC 3.0 time interleaving (A/322 section 7.1) for the PLP cells: the Convolutional Time Interleaver (CTI mode) and the cell interleaver
// and twisted block interleaver of the Hybrid Time Interleaver (HTI mode) and its convolutional delay line (inter-subframe interleaving,
// L1D_plp_HTI_inter_subframe = 1).
#pragma once
#include "dect2/common/ring.h"
#include <deque>
#include <vector>

namespace dect2 {
namespace atsc3 {

// L1D_plp_CTI_depth (Table 9.24) to the number of rows; `extended` is L1D_plp_TI_extended_interleaving (QPSK only)
int ctiRows(int depthCode, bool extended);

// Convolutional Time Interleaver: Nrows delay lines, line k holds k cells. The initial content is a PRBS-generated sequence of cells made with
// `constellation` (eta bits per cell) as A/322 7.1.4.2 describes, so the first output cells after start-up are the initial state.
class CtiInterleaver {
public:
    CtiInterleaver(int rows, int bitsPerCell, const std::vector<cf32>& constellation, int startRow = 0);
    int rows() const { return rows_; }
    cf32 push(cf32 in);   // one cell in, one cell out
    std::vector<cf32> process(const std::vector<cf32>& in);
private:
    int rows_, row_;
    std::vector<std::deque<cf32>> lines_;
};

// The matching de-interleaver: line k holds (rows - 1 - k) cells, so that the total delay of every cell is rows * (rows - 1) cells.
class CtiDeinterleaver {
public:
    CtiDeinterleaver(int rows, int startRow = 0);
    cf32 push(cf32 in);
    std::vector<cf32> process(const std::vector<cf32>& in);
    int latency() const { return rows_ * (rows_ - 1); }   // cells before the output is the real signal
    int rows() const { return rows_; }
    int row() const { return row_; }                      // the commutator: the row the next cell goes to
private:
    int rows_, row_;
    std::vector<std::deque<cf32>> lines_;
};

// Hybrid Time Interleaver, intra-subframe. A TI block holds `nFec` FEC blocks of `cellsPerBlock` cells; nFecMax is L1D_plp_HTI_num_fec_blocks_max
// divided by the number of TI blocks (the number of columns of the twisted block interleaver).
std::vector<int> htiCellPermutation(int cellsPerBlock, int blockIndex);      // L_r(q) for FEC block r of a TI block
std::vector<cf32> htiCellInterleave(const std::vector<cf32>& tiBlock, int cellsPerBlock, int nFec);
std::vector<cf32> htiCellDeinterleave(const std::vector<cf32>& tiBlock, int cellsPerBlock, int nFec);
std::vector<int> htiTwistedReadOrder(int cellsPerBlock, int nFec, int nFecMax);   // memory position read at output index i (virtual cells skipped)
std::vector<cf32> htiBlockInterleave(const std::vector<cf32>& tiBlock, int cellsPerBlock, int nFec, int nFecMax);
std::vector<cf32> htiBlockDeinterleave(const std::vector<cf32>& tiBlock, int cellsPerBlock, int nFec, int nFecMax);
// Both steps (cell interleaver optional): FEC blocks of one TI block in, interleaved cells out and back.
std::vector<cf32> htiInterleave(const std::vector<cf32>& tiBlock, int cellsPerBlock, int nFec, int nFecMax, bool cellInterleaver);
std::vector<cf32> htiDeinterleave(const std::vector<cf32>& tiBlock, int cellsPerBlock, int nFec, int nFecMax, bool cellInterleaver);

// Inter-subframe HTI (A/322 7.1.5.5 to 7.1.5.7): one TI block per interleaving frame (IF), cell and twisted block interleaver as above, then the
// convolutional delay line spreads it over nIu subframes. Row p of the twisted block interleaver's output (its cells read in order, cut into
// rows of nFec cells; the delay line's switches move on after each row, A/322 Figure 7.8) goes to branch p mod nIu, whose i delays are i
// subframes long, so the IF that began in subframe m has its rows p with p mod nIu = i in subframe m + i, at row position p. The subframe's
// cells are the rows 0 to cellsPerBlock - 1 in order, row p from the IF that began p mod nIu subframes before. Before the start of the
// transmission the delay line holds the PRBS initial state of 7.1.5.7 (interleaving frames of one FEC block).
//   cellsPerBlock = Nr, the rows; nIu = L1D_plp_HTI_num_ti_blocks + 1; nFecMax = L1D_plp_HTI_num_fec_blocks_max + 1.
class HtiInterTx {
public:
    HtiInterTx(int cellsPerBlock, int nIu, int nFecMax, bool cellInterleaver, int bitsPerCell, const std::vector<cf32>& constellation);
    bool matches(int cellsPerBlock, int nIu, int nFecMax, bool cellInterleaver, int bitsPerCell) const;
    // The IF that begins in the next subframe (nFec FEC blocks of cellsPerBlock cells, back to back) in; the cells of that subframe out.
    // Empty when nFec is not between 1 and nFecMax.
    std::vector<cf32> push(const std::vector<cf32>& fecBlocks, int nFec);
    // L1D_plp_HTI_num_fec_blocks + 1 for the subframe pushed last: entry k = the FEC blocks of the IF that began k subframes before (1 before the start).
    std::vector<int> numFecList() const;
private:
    cf32 initCell(int branch, long subframe, int visit) const;
    int nr_, niu_, nmax_, eta_;
    bool ci_;
    int lIu_, nLarge_;
    std::vector<cf32> init_;
    std::vector<int> initOffset_;
    std::deque<std::vector<std::vector<cf32>>> rows_;   // rows of the last nIu IFs, the newest last
    std::deque<int> nfec_;
    long count_ = 0;                                    // IFs pushed
};

// The receiver's side: subframes of the PLP's cells in, FEC blocks out, nIu - 1 subframes late.
class HtiInterRx {
public:
    HtiInterRx(int cellsPerBlock, int nIu, int nFecMax, bool cellInterleaver);
    bool matches(int cellsPerBlock, int nIu, int nFecMax, bool cellInterleaver) const;
    // The PLP's cells of one subframe (weights: their channel state, optional) and numFec (entry k = FEC blocks of the IF that began k subframes
    // before, L1D_plp_HTI_num_fec_blocks + 1, nIu entries). Returns false (and forgets the subframes before) when the numbers do not fit the cells.
    // `blocks` (and `wblocks`) receive the FEC blocks of the IF that this subframe completes (none for the first nIu - 1 subframes).
    bool push(const std::vector<cf32>& cells, const std::vector<float>* weights, const std::vector<int>& numFec, std::vector<std::vector<cf32>>& blocks,
              std::vector<std::vector<float>>* wblocks);
    void reset() { hist_.clear(); }
private:
    struct Sub { std::vector<std::vector<cf32>> rows; std::vector<std::vector<float>> w; };
    int nr_, niu_, nmax_;
    bool ci_;
    std::deque<Sub> hist_;
};

// Number of FEC blocks in TI block s of an interleaving frame with `nFecIf` FEC blocks and `nTi` TI blocks (A/322 7.1.5.1).
int htiBlocksInTiBlock(int nFecIf, int nTi, int s);

} // namespace atsc3
} // namespace dect2
