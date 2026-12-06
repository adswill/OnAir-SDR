// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/diag.h"
#include "dect2/atsc3/atsc3_ti.h"
#include "dect2/atsc3/atsc3_bb.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace atsc3 {

int ctiRows(int code, bool extended) {
    static const int rows[4] = {512, 724, 887, 1024};   // Table 9.24: 50, 100, 150 and 200 ms
    const int r = extended ? (code == 2 ? 1254 : code == 3 ? 1448 : 0) : (code >= 0 && code < 4 ? rows[code] : 0);
    if (r == 0) DIAG_DEBUG_EVERY(234863, 10.0, "ATSC 3.0 convolutional time interleaver depth code %d%s is not defined, so the PLP that uses it is not de-interleaved.", code, extended ? " (extended)" : "");
    return r;
}

CtiInterleaver::CtiInterleaver(int rows, int eta, const std::vector<cf32>& cons, int startRow) : rows_(rows), row_(startRow % rows), lines_(rows) {
    // initial state: eta * rows * (rows - 1) / 2 PRBS bits mapped to cells, filled left to right and top to bottom starting with line 1
    long cellsNeeded = (long)rows * (rows - 1) / 2;
    auto bits = bbScrambleSequence((int)(cellsNeeded * eta));
    long q = 0;
    for (int k = 1; k < rows; k++)
        for (int e = 0; e < k; e++) {
            int label = 0;
            for (int b = 0; b < eta; b++) label = (label << 1) | bits[q * eta + b];
            // delay elements are numbered from the left; the right-most one is output first, so it is the front of the queue
            lines_[k].push_back(cons[label]);
            q++;
        }
    // the leftmost element (first filled) is the newest: reverse so that front = right-most
    for (int k = 1; k < rows; k++) std::reverse(lines_[k].begin(), lines_[k].end());
}

cf32 CtiInterleaver::push(cf32 in) {
    cf32 out = in;
    if (row_ > 0) {
        out = lines_[row_].front();
        lines_[row_].pop_front();
        lines_[row_].push_back(in);
    }
    row_ = (row_ + 1) % rows_;
    return out;
}

std::vector<cf32> CtiInterleaver::process(const std::vector<cf32>& in) {
    std::vector<cf32> out;
    out.reserve(in.size());
    for (auto& c : in) out.push_back(push(c));
    return out;
}

CtiDeinterleaver::CtiDeinterleaver(int rows, int startRow) : rows_(rows), row_(startRow % rows), lines_(rows) {
    for (int k = 0; k < rows; k++) lines_[k].assign(rows - 1 - k, cf32(0, 0));
}

cf32 CtiDeinterleaver::push(cf32 in) {
    cf32 out = in;
    if (!lines_[row_].empty()) {
        out = lines_[row_].front();
        lines_[row_].pop_front();
        lines_[row_].push_back(in);
    }
    row_ = (row_ + 1) % rows_;
    return out;
}

std::vector<cf32> CtiDeinterleaver::process(const std::vector<cf32>& in) {
    std::vector<cf32> out;
    out.reserve(in.size());
    for (auto& c : in) out.push_back(push(c));
    return out;
}

// ---- HTI

namespace {

int log2ceil(int n) { int b = 0; while ((1 << b) < n) b++; return b; }

}

std::vector<int> htiCellPermutation(int cells, int r) {
    const int nr = log2ceil(cells);
    std::vector<int> l0;
    l0.reserve(cells);
    unsigned lo = 0;   // N_i[nr-2 .. 0]
    for (int i = 0; i < (1 << nr); i++) {
        if (i == 2) lo = 1;
        else if (i > 2) {
            unsigned fb;
            switch (nr) {
            case 11: fb = ((lo >> 0) ^ (lo >> 3)) & 1; break;
            case 12: fb = ((lo >> 0) ^ (lo >> 2)) & 1; break;
            case 13: fb = ((lo >> 0) ^ (lo >> 1) ^ (lo >> 4) ^ (lo >> 6)) & 1; break;
            case 14: fb = ((lo >> 0) ^ (lo >> 1) ^ (lo >> 4) ^ (lo >> 5) ^ (lo >> 9) ^ (lo >> 11)) & 1; break;
            default: fb = ((lo >> 0) ^ (lo >> 1) ^ (lo >> 2) ^ (lo >> 12)) & 1; break;
            }
            lo = (lo >> 1) | (fb << (nr - 2));
        }
        unsigned v = ((unsigned)(i & 1) << (nr - 1)) | lo;
        if ((int)v < cells) l0.push_back((int)v);
    }
    // shift P(r): bit-reversed counter, skipping values that are too large
    int k = 0, p = 0;
    for (int rr = 0; rr <= r; rr++) {
        p = cells;
        while (p >= cells) {
            int v = 0;
            for (int j = 0; j < nr; j++) v |= ((k >> j) & 1) << (nr - 1 - j);
            p = v;
            k++;
        }
    }
    std::vector<int> perm(cells);
    for (int q = 0; q < cells; q++) perm[q] = (l0[q] + p) % cells;
    return perm;
}

std::vector<cf32> htiCellInterleave(const std::vector<cf32>& in, int cells, int nFec) {
    std::vector<cf32> out(in.size());
    for (int r = 0; r < nFec; r++) {
        auto perm = htiCellPermutation(cells, r);
        for (int q = 0; q < cells; q++) out[(size_t)r * cells + q] = in[(size_t)r * cells + perm[q]];   // d(q) = g(L(q))
    }
    return out;
}

std::vector<cf32> htiCellDeinterleave(const std::vector<cf32>& in, int cells, int nFec) {
    std::vector<cf32> out(in.size());
    for (int r = 0; r < nFec; r++) {
        auto perm = htiCellPermutation(cells, r);
        for (int q = 0; q < cells; q++) out[(size_t)r * cells + perm[q]] = in[(size_t)r * cells + q];
    }
    return out;
}

std::vector<int> htiTwistedReadOrder(int nr, int nFec, int nMax) {
    const int nVirtual = nMax - nFec;
    std::vector<int> order;
    order.reserve((size_t)nFec * nr);
    const long total = (long)nr * nMax;
    for (long i = 0; i < total; i++) {
        long R = i % nr, T = R % nMax, C = (T + i / nr) % nMax;
        long theta = nr * C + R;
        if (theta >= (long)nVirtual * nr) order.push_back((int)(theta - (long)nVirtual * nr));   // position among the data cells (virtual columns come first)
    }
    return order;
}

std::vector<cf32> htiBlockInterleave(const std::vector<cf32>& in, int cells, int nFec, int nMax) {
    auto order = htiTwistedReadOrder(cells, nFec, nMax);
    std::vector<cf32> out(order.size());
    for (size_t i = 0; i < order.size(); i++) out[i] = in[order[i]];
    return out;
}

std::vector<cf32> htiBlockDeinterleave(const std::vector<cf32>& in, int cells, int nFec, int nMax) {
    auto order = htiTwistedReadOrder(cells, nFec, nMax);
    std::vector<cf32> out(order.size());
    for (size_t i = 0; i < order.size() && i < in.size(); i++) out[order[i]] = in[i];
    return out;
}

std::vector<cf32> htiInterleave(const std::vector<cf32>& in, int cells, int nFec, int nMax, bool ci) {
    auto x = ci ? htiCellInterleave(in, cells, nFec) : in;
    return htiBlockInterleave(x, cells, nFec, nMax);
}

std::vector<cf32> htiDeinterleave(const std::vector<cf32>& in, int cells, int nFec, int nMax, bool ci) {
    auto x = htiBlockDeinterleave(in, cells, nFec, nMax);
    return ci ? htiCellDeinterleave(x, cells, nFec) : x;
}

int htiBlocksInTiBlock(int nFecIf, int nTi, int s) {
    if (nTi <= 1) return nFecIf;
    int base = nFecIf / nTi, rem = nFecIf % nTi;
    return s < nTi - rem ? base : base + 1;
}

// ---- inter-subframe HTI

HtiInterTx::HtiInterTx(int cells, int nIu, int nFecMax, bool ci, int eta, const std::vector<cf32>& cons)
    : nr_(cells), niu_(std::max(1, nIu)), nmax_(nFecMax), eta_(eta), ci_(ci) {
    lIu_ = nr_ / niu_;
    nLarge_ = nr_ % niu_;
    // initial state: branch i takes i * (L_IU + 1) cells when i < N_large, else i * L_IU (none for branch 0), one branch after the other
    initOffset_.assign((size_t)niu_ + 1, 0);
    for (int i = 0; i < niu_; i++) initOffset_[(size_t)i + 1] = initOffset_[(size_t)i] + i * (lIu_ + (i < nLarge_ ? 1 : 0));
    const int total = initOffset_[(size_t)niu_];
    if (total > 0 && !cons.empty()) {
        auto bits = bbScrambleSequence(total * eta_);
        for (int q = 0; q < total; q++) {
            int label = 0;
            for (int b = 0; b < eta_; b++) label = (label << 1) | bits[(size_t)q * eta_ + b];
            init_.push_back(cons[(size_t)label % cons.size()]);
        }
    } else init_.assign((size_t)total, cf32(0, 0));
}

bool HtiInterTx::matches(int cells, int nIu, int nFecMax, bool ci, int eta) const {
    return cells == nr_ && std::max(1, nIu) == niu_ && nFecMax == nmax_ && ci == ci_ && eta == eta_;
}

cf32 HtiInterTx::initCell(int branch, long subframe, int visit) const {
    const int visits = lIu_ + (branch < nLarge_ ? 1 : 0);
    const size_t at = (size_t)initOffset_[(size_t)branch] + (size_t)subframe * visits + visit;
    return at < init_.size() ? init_[at] : cf32(0, 0);
}

std::vector<cf32> HtiInterTx::push(const std::vector<cf32>& fecBlocks, int nFec) {
    if (nFec < 1 || nFec > nmax_ || fecBlocks.size() != (size_t)nFec * nr_) return {};
    const std::vector<cf32> stream = htiInterleave(fecBlocks, nr_, nFec, nmax_, ci_);
    std::vector<std::vector<cf32>> rows((size_t)nr_);
    for (int p = 0; p < nr_; p++) rows[(size_t)p].assign(stream.begin() + (long)p * nFec, stream.begin() + (long)(p + 1) * nFec);
    rows_.push_back(std::move(rows));
    nfec_.push_back(nFec);
    if ((int)rows_.size() > niu_) { rows_.pop_front(); nfec_.pop_front(); }
    const long m = count_++;   // this subframe
    std::vector<cf32> out;
    for (int p = 0; p < nr_; p++) {
        const int i = p % niu_;
        if (m - i < 0) out.push_back(initCell(i, m, p / niu_));
        else { const auto& r = rows_[rows_.size() - 1 - (size_t)i][(size_t)p]; out.insert(out.end(), r.begin(), r.end()); }
    }
    return out;
}

std::vector<int> HtiInterTx::numFecList() const {
    std::vector<int> l((size_t)niu_, 1);
    for (int k = 0; k < niu_; k++)
        if (count_ - 1 - k >= 0 && (size_t)k < nfec_.size()) l[(size_t)k] = nfec_[nfec_.size() - 1 - (size_t)k];
    return l;
}

HtiInterRx::HtiInterRx(int cells, int nIu, int nFecMax, bool ci) : nr_(cells), niu_(std::max(1, nIu)), nmax_(nFecMax), ci_(ci) {}

bool HtiInterRx::matches(int cells, int nIu, int nFecMax, bool ci) const { return cells == nr_ && std::max(1, nIu) == niu_ && nFecMax == nmax_ && ci == ci_; }

bool HtiInterRx::push(const std::vector<cf32>& cells, const std::vector<float>* weights, const std::vector<int>& numFec, std::vector<std::vector<cf32>>& blocks,
                      std::vector<std::vector<float>>* wblocks) {
    blocks.clear();
    if (wblocks) wblocks->clear();
    if ((int)numFec.size() < niu_) { hist_.clear(); return false; }
    const bool haveW = weights && weights->size() == cells.size();
    Sub sub;
    sub.rows.resize((size_t)nr_);
    if (haveW) sub.w.resize((size_t)nr_);
    size_t pos = 0;
    for (int p = 0; p < nr_; p++) {
        const size_t len = (size_t)std::max(0, numFec[(size_t)(p % niu_)]);
        if (len == 0 || pos + len > cells.size()) { hist_.clear(); return false; }
        sub.rows[(size_t)p].assign(cells.begin() + (long)pos, cells.begin() + (long)(pos + len));
        if (haveW) sub.w[(size_t)p].assign(weights->begin() + (long)pos, weights->begin() + (long)(pos + len));
        pos += len;
    }
    if (pos != cells.size()) { hist_.clear(); return false; }
    hist_.push_back(std::move(sub));
    if ((int)hist_.size() > niu_) hist_.pop_front();
    if ((int)hist_.size() < niu_) return true;   // the interleaving frame that began in the oldest of these is complete only with this subframe
    const int nFec = numFec[(size_t)(niu_ - 1)];   // the IF that began niu - 1 subframes ago
    if (nFec < 1 || nFec > nmax_) { hist_.clear(); return false; }
    std::vector<cf32> stream;
    std::vector<cf32> wstream;
    for (int p = 0; p < nr_; p++) {
        const Sub& s = hist_[(size_t)(p % niu_)];   // hist_[0] is the subframe the IF began in
        const auto& r = s.rows[(size_t)p];
        if ((int)r.size() != nFec) { hist_.clear(); return false; }
        stream.insert(stream.end(), r.begin(), r.end());
        if (haveW) for (float v : s.w[(size_t)p]) wstream.emplace_back(v, 0.f);
    }
    const std::vector<cf32> de = htiDeinterleave(stream, nr_, nFec, nmax_, ci_);
    std::vector<cf32> dw;
    if (haveW) dw = htiDeinterleave(wstream, nr_, nFec, nmax_, ci_);   // the weights through the same de-interleaver (as real parts)
    for (int f = 0; f < nFec && (size_t)(f + 1) * nr_ <= de.size(); f++) {
        blocks.emplace_back(de.begin() + (long)f * nr_, de.begin() + (long)(f + 1) * nr_);
        if (wblocks && haveW && dw.size() == de.size()) {
            wblocks->emplace_back((size_t)nr_);
            for (int i = 0; i < nr_; i++) wblocks->back()[(size_t)i] = dw[(size_t)f * nr_ + i].real();
        }
    }
    return true;
}

} // namespace atsc3
} // namespace dect2
