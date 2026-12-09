// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/diag.h"
#include "dect2/common/stage_prof.h"
#include "dect2/atsc3/atsc3_bicm.h"
#include "dect2/atsc3/atsc3_ldpc_q16.h"
#include "atsc3_data_tables.h"
#include "atsc3_ldpc.h"
#include "dect2/dsp/ldpc.h"
#include "dect2/dsp/gpu_ldpc.h"
#include "dect2/dsp/gpu_policy.h"
#include <cstdlib>
#include "dect2/atsc3/atsc3_l1.h"
#include "dect2/dsp/simd.h"
#include "dect2/t2/t2fec.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include "dect2/common/bits.h"
#include "dect2/common/mathconst.h"

namespace dect2 {
namespace atsc3 {

namespace {

constexpr int kMaxBlocks = 16;   // per decodeBatch call
static_assert(Ldpc::kBatch == kMaxBlocks, "the batch decoder takes as many words as decodeBatch");

// Table 6.8 and 6.9: block interleaver type (0 = A, 1 = B), rates 2/15 .. 13/15
const char* kTypes64[6] = {"AAAAAAAAAAAA", "AAABAABBAAAA", "AAAAABABBAAB", "AAABBBBABBAB", "AAABABABBBAA", "AAAAABAAAAAA"};
const char* kTypes16[4] = {"AAAABBABAAAA", "AAAABBABABAB", "AAAABBABAAAA", "AAAABAAAABAA"};

int modIndex(int eta) { return eta / 2 - 1; }   // 2, 4, 6, 8, 10, 12 -> 0..5

int grayInverse(int g) { return (int)dect2::bits::grayInverse((uint32_t)g); }

std::vector<cf32> buildPoints(int eta, int rate15) {
    if (eta == 2) {
        const float s = dect2::math::k1OverSqrt2f;
        return {cf32(s, s), cf32(-s, s), cf32(s, -s), cf32(-s, -s)};
    }
    const float* v = nucVectors(eta, rate15);
    if (!v) return {};
    const int M = 1 << eta;
    std::vector<cf32> x(M);
    if (eta <= 8) {
        int b = M / 4;
        for (int i = 0; i < b; i++) {
            cf32 w(v[2 * i], v[2 * i + 1]);
            x[i] = w; x[b + i] = -std::conj(w); x[2 * b + i] = std::conj(w); x[3 * b + i] = -w;
        }
        return x;
    }
    // 1D non-uniform: the real part uses the odd label bits, the imaginary part the even ones; sign bit first, then a Gray code of the magnitude
    const int half = eta / 2, P = 1 << (half - 1);
    auto dim = [&](const int* bits) {
        int g = 0;
        for (int i = 1; i < half; i++) g = (g << 1) | bits[i];
        int p = P - 1 - grayInverse(g);
        return bits[0] ? -v[p] : v[p];
    };
    for (int label = 0; label < M; label++) {
        int y[12], re[6], im[6];
        for (int k = 0; k < eta; k++) y[k] = (label >> (eta - 1 - k)) & 1;
        for (int i = 0; i < half; i++) { re[i] = y[2 * i + 1]; im[i] = y[2 * i]; }
        x[label] = cf32(dim(re), dim(im));
    }
    return x;
}

std::vector<int> parityMap(const Ldpc& c) {   // u(K + 360 t + s) = lambda(K + Q s + t)
    std::vector<int> m(c.n());
    for (int i = 0; i < c.n(); i++) m[i] = i;
    int Q = c.typeBQ();
    if (Q > 0)
        for (int s = 0; s < 360; s++)
            for (int t = 0; t < Q; t++) m[c.k() + 360 * t + s] = c.k() + Q * s + t;
    return m;
}

// Max-log soft bits for constellations of up to 256 points. kLanes cells are measured side by side, so every inner loop is element by element
// and the compiler vectorises it.
constexpr int kLanes = 8;

DECT2_SIMD_BODY void minInto(float* a, const float* b) {
    for (int l = 0; l < kLanes; l++) a[l] = b[l] < a[l] ? b[l] : a[l];
}

// d[i] is the squared distance to the point (or group of points) with label i, 2^bits entries; destroyed. For each label bit, most significant
// first: the best of either half gives the soft bit, then the two halves are merged, which removes that bit from the label.
DECT2_SIMD_BODY void labelBits(float (*d)[kLanes], int bits, int firstBit, int eta, int cell, int count, float invNv, const int* perm, float* llr) {
    for (int k = 0; k < bits; k++) {
        const int h = 1 << (bits - 1 - k);
        float zero[kLanes], one[kLanes];
        for (int l = 0; l < kLanes; l++) { zero[l] = d[0][l]; one[l] = d[h][l]; }
        for (int i = 1; i < h; i++) { minInto(zero, d[i]); minInto(one, d[h + i]); }
        for (int l = 0; l < count; l++) llr[perm[(cell + l) * eta + firstBit + k]] = (one[l] - zero[l]) * invNv;
        for (int i = 0; i < h; i++) minInto(d[i], d[h + i]);
    }
}

DECT2_SIMD_BODY void llrCellsBody(const float* pr, const float* pi, int eta, const cf32* cells, int nc, float invNv, const int* perm, float* llr) {
    const int M = 1 << eta;
    float d[256][kLanes];
    for (int s = 0; s < nc; s += kLanes) {
        const int count = nc - s < kLanes ? nc - s : kLanes;
        float x[kLanes] = {}, y[kLanes] = {};
        for (int l = 0; l < count; l++) { x[l] = cells[s + l].real(); y[l] = cells[s + l].imag(); }
        for (int i = 0; i < M; i++)
            for (int l = 0; l < kLanes; l++) {
                const float u = x[l] - pr[i], v = y[l] - pi[i];
                d[i][l] = u * u + v * v;
            }
        labelBits(d, eta, 0, eta, s, count, invNv, perm, llr);
    }
}
DECT2_AVX2_DISPATCH(void, llrCells, (const float* pr, const float* pi, int eta, const cf32* cells, int nc, float invNv, const int* perm, float* llr), (pr, pi, eta, cells, nc, invNv, perm, llr))
// The same when the points are a first quadrant w and its mirror images -conj(w), conj(w), -w: the cell is folded into the first quadrant and
// only the 2^(eta-2) points there are measured. y0 says that the imaginary part is negative and y1 the real part, so each of those compares the
// best point with the best one mirrored across the matching axis; the other bits do not depend on the quadrant.
DECT2_SIMD_BODY void llrCellsQuadBody(const float* qa, const float* qb, int eta, const cf32* cells, int nc, float invNv, const int* perm, float* llr) {
    const int B = 1 << (eta - 2);
    float d[64][kLanes];
    for (int s = 0; s < nc; s += kLanes) {
        const int count = nc - s < kLanes ? nc - s : kLanes;
        float x[kLanes] = {}, y[kLanes] = {};
        for (int l = 0; l < count; l++) { x[l] = std::fabs(cells[s + l].real()); y[l] = std::fabs(cells[s + l].imag()); }
        float best[kLanes], overReal[kLanes], overImag[kLanes];   // overReal: mirrored across the real axis (imaginary part negated)
        for (int l = 0; l < kLanes; l++) best[l] = overReal[l] = overImag[l] = 1e30f;
        for (int i = 0; i < B; i++) {
            float mr[kLanes], mi[kLanes];
            for (int l = 0; l < kLanes; l++) {
                const float u = x[l] - qa[i], v = y[l] - qb[i], um = x[l] + qa[i], vm = y[l] + qb[i];
                d[i][l] = u * u + v * v;
                mr[l] = u * u + vm * vm;
                mi[l] = um * um + v * v;
            }
            minInto(best, d[i]);
            minInto(overReal, mr);
            minInto(overImag, mi);
        }
        for (int l = 0; l < count; l++) {
            const float g0 = (overReal[l] - best[l]) * invNv, g1 = (overImag[l] - best[l]) * invNv;
            llr[perm[(s + l) * eta]] = cells[s + l].imag() < 0 ? -g0 : g0;
            llr[perm[(s + l) * eta + 1]] = cells[s + l].real() < 0 ? -g1 : g1;
        }
        labelBits(d, eta - 2, 2, eta, s, count, invNv, perm, llr);
    }
}
DECT2_AVX2_DISPATCH(void, llrCellsQuad, (const float* qa, const float* qb, int eta, const cf32* cells, int nc, float invNv, const int* perm, float* llr), (qa, qb, eta, cells, nc, invNv, perm, llr))

} // namespace

int blockInterleaverType(int n, int eta, int rate15) {
    const char* row = n == 64800 ? (eta >= 2 && eta <= 12 ? kTypes64[modIndex(eta)] : nullptr) : (eta >= 2 && eta <= 8 ? kTypes16[modIndex(eta)] : nullptr);
    if (!row || rate15 < 2 || rate15 > 13) return -1;
    return row[rate15 - 2] == 'A' ? 0 : 1;
}

std::vector<int> blockInterleaverMap(int n, int eta, int type) {
    std::vector<int> m(n);
    if (type == 0) {
        static const int nr1_64[6] = {32400, 16200, 10800, 7920, 6480, 5400}, nr2_64[6] = {0, 0, 0, 180, 0, 0};
        static const int nr1_16[4] = {7920, 3960, 2520, 1800}, nr2_16[4] = {180, 90, 180, 225};
        int mi = modIndex(eta);
        int nr1 = n == 64800 ? nr1_64[mi] : nr1_16[mi], nr2 = n == 64800 ? nr2_64[mi] : nr2_16[mi];
        for (int j = 0; j < n; j++) {
            int r = j / eta, c = j % eta;
            m[j] = r < nr1 ? c * nr1 + r : eta * nr1 + c * nr2 + (r - nr1);
        }
    } else {
        static const int p1_64[6] = {64800, 64800, 64800, 63360, 64800, 64800}, p1_16[4] = {15840, 15840, 15120, 14400};
        int mi = modIndex(eta);
        int part1 = n == 64800 ? p1_64[mi] : p1_16[mi];
        for (int j = 0; j < n; j++) {
            if (j < part1) {
                int set = j / (eta * 360), within = j % (eta * 360);
                int col = within / eta, row = within % eta;
                m[j] = set * eta * 360 + row * 360 + col;
            } else m[j] = j;
        }
    }
    return m;
}

Bicm::Bicm(const BicmConfig& c) : cfg_(c) {
    const int n = c.nInner, eta = c.bitsPerCell;
    if ((n != 16200 && n != 64800) || c.rate15 < 2 || c.rate15 > 13 || eta < 2 || eta > 12 || eta % 2) {
        DIAG_DEBUG_EVERY(437104, 10.0, "An ATSC 3.0 FEC block with %d inner bits, code rate %d/15 and %d bits per cell is not a valid combination, so its PLP cannot be decoded.", n, c.rate15, eta);
        return;
    }
    if (n == 16200 && eta > 8) {
        DIAG_DEBUG_EVERY(464614, 10.0, "An ATSC 3.0 16200-bit FEC block cannot use %d bits per cell (8 at most), so its PLP cannot be decoded.", eta);
        return;
    }
    const Ldpc& ldpc = ldpcCode(n, c.rate15);
    if (!ldpc.ok()) {
        DIAG_DEBUG_EVERY(944753, 10.0, "The ATSC 3.0 LDPC code for %d bits at rate %d/15 could not be built, so its PLP cannot be decoded.", n, c.rate15);
        return;
    }
    kLdpc_ = ldpc.k();
    const int mouter = c.outer == 0 ? (n == 64800 ? 192 : 168) : c.outer == 1 ? 32 : 0;
    kPayload_ = kLdpc_ - mouter;
    points_ = buildPoints(eta, c.rate15);
    if (points_.empty()) {
        DIAG_DEBUG_EVERY(709268, 10.0, "No ATSC 3.0 constellation exists for %d bits per cell at rate %d/15, so its PLP cannot be decoded.", eta, c.rate15);
        return;
    }
    if (eta <= 8) {
        const int B = 1 << (eta - 2);
        const auto same = [](cf32 a, cf32 b) { return std::abs(a - b) <= 1e-6f; };
        quad_ = true;
        for (int i = 0; i < B && quad_; i++) {
            const cf32 w = points_[i];
            quad_ = w.real() > 0 && w.imag() > 0 && same(points_[B + i], -std::conj(w)) && same(points_[2 * B + i], std::conj(w)) && same(points_[3 * B + i], -w);
        }
        if (quad_)
            for (int i = 0; i < B; i++) { qa_.push_back(points_[i].real()); qb_.push_back(points_[i].imag()); }
    }
    int type = blockInterleaverType(n, eta, c.rate15);
    const unsigned short* pi = groupPermutation(n, eta, c.rate15);
    if (type < 0 || !pi) {
        DIAG_DEBUG_EVERY(206413, 10.0, "No ATSC 3.0 bit interleaver is defined for %d bits, %d bits per cell and rate %d/15, so its PLP cannot be decoded.", n, eta, c.rate15);
        return;
    }
    auto m1 = parityMap(ldpc);
    auto m3 = blockInterleaverMap(n, eta, type);
    perm_.resize(n);
    for (int j = 0; j < n; j++) {
        int v = m3[j];                         // position in the group-wise interleaved word
        int grp = v / 360, off = v % 360;
        int u = pi[grp] * 360 + off;           // position in the parity-interleaved word
        perm_[j] = m1[u];                      // bit of the LDPC code word
    }
    ok_ = true;
}

std::vector<cf32> Bicm::encode(const std::vector<uint8_t>& payload) const {
    if (!ok_ || (int)payload.size() != kPayload_) return {};
    std::vector<uint8_t> bits(payload);
    if (cfg_.outer == 0) {
        const BchCode bch(cfg_.nInner == 16200, 12);
        bch.encode(bits, kPayload_);
    } else if (cfg_.outer == 1) {
        uint32_t crc = l1Crc32(bits.data(), (int)bits.size());
        for (int i = 31; i >= 0; i--) bits.push_back((crc >> i) & 1);
    }
    ldpcCode(cfg_.nInner, cfg_.rate15).encode(bits);
    const int eta = cfg_.bitsPerCell, nc = cells();
    std::vector<cf32> out(nc);
    for (int s = 0; s < nc; s++) {
        int label = 0;
        for (int k = 0; k < eta; k++) label = (label << 1) | bits[perm_[s * eta + k]];
        out[s] = points_[label];
    }
    return out;
}

void Bicm::llrs(const cf32* cells, float noiseVar, std::vector<float>& llr, const float* w) const {
    DECT2_STAGE("a3.demap");
    const int eta = cfg_.bitsPerCell, nc = this->cells(), M = 1 << eta;
    const float nv = std::max(noiseVar, 1e-5f);
    llr.resize((size_t)cfg_.nInner);
    if (eta <= 8) {
        if (quad_) llrCellsQuad(qa_.data(), qb_.data(), eta, cells, nc, 1.f / nv, perm_.data(), llr.data());
        else {
            std::vector<float> pr((size_t)M), pi((size_t)M);
            for (int i = 0; i < M; i++) { pr[(size_t)i] = points_[(size_t)i].real(); pi[(size_t)i] = points_[(size_t)i].imag(); }
            llrCells(pr.data(), pi.data(), eta, cells, nc, 1.f / nv, perm_.data(), llr.data());
        }
    } else {
        // separable: one dimension at a time over the 2^(eta/2) levels of that dimension
        const int half = eta / 2, L = 1 << half;
        std::vector<float> lev(L);
        // levels of the real dimension for each half-label (bits y1, y3, ...): taken from points whose imaginary label bits are 0
        std::vector<float> levRe(L), levIm(L);
        for (int hl = 0; hl < L; hl++) {
            int labRe = 0, labIm = 0;
            for (int i = 0; i < half; i++) {
                int b = (hl >> (half - 1 - i)) & 1;
                labRe |= b << (eta - 1 - (2 * i + 1));
                labIm |= b << (eta - 1 - (2 * i));
            }
            levRe[hl] = points_[labRe].real();
            levIm[hl] = points_[labIm].imag();
        }
        for (int s = 0; s < nc; s++) {
            for (int dimI = 0; dimI < 2; dimI++) {
                float z = dimI == 0 ? cells[s].real() : cells[s].imag();
                const std::vector<float>& lv = dimI == 0 ? levRe : levIm;
                float best0[6], best1[6];
                for (int i = 0; i < half; i++) best0[i] = best1[i] = 1e30f;
                for (int hl = 0; hl < L; hl++) {
                    float d = (z - lv[hl]) * (z - lv[hl]);
                    for (int i = 0; i < half; i++) {
                        if ((hl >> (half - 1 - i)) & 1) best1[i] = std::min(best1[i], d); else best0[i] = std::min(best0[i], d);
                    }
                }
                for (int i = 0; i < half; i++) {
                    int k = 2 * i + (dimI == 0 ? 1 : 0);   // real part: y1, y3, ...; imaginary part: y0, y2, ...
                    llr[perm_[s * eta + k]] = (best1[i] - best0[i]) / nv;
                }
            }
        }
    }
    // the channel state of each cell: a cell in a fade carries less, one on a strong carrier more (the soft bits of noise noiseVar / w)
    if (w) for (int s = 0; s < nc; s++) { const float g = w[s]; if (g == 1.f) continue; for (int k = 0; k < eta; k++) llr[(size_t)perm_[(size_t)(s * eta + k)]] *= g; }
    // a few soft bits that are very sure and wrong can stop min-sum from converging, so none is allowed to be that sure
    for (float& v : llr) v = std::min(20.f, std::max(-20.f, v));
}

bool Bicm::finish(const std::vector<uint8_t>& hard, std::vector<uint8_t>& payload) const {
    DECT2_STAGE("a3.bch");
    std::vector<uint8_t> bits(hard.begin(), hard.begin() + kLdpc_);
    if (cfg_.outer == 0) {
        const BchCode bch(cfg_.nInner == 16200, 12);
        if (bch.decode(bits) < 0) {
            DIAG_DEBUG_EVERY(104677, 5.0, "An ATSC 3.0 FEC block passed LDPC but failed its BCH check, so the block is lost.");
            return false;
        }
        bits.resize(kPayload_);
    } else if (cfg_.outer == 1) {
        uint32_t want = l1Crc32(bits.data(), kPayload_), got = 0;
        for (int i = kPayload_; i < kLdpc_; i++) got = (got << 1) | bits[i];
        if (want != got) {
            DIAG_DEBUG_EVERY(997927, 5.0, "An ATSC 3.0 FEC block passed LDPC but its CRC-32 does not match, so the block is lost.");
            return false;
        }
        bits.resize(kPayload_);
    }
    payload.swap(bits);
    return true;
}

bool Bicm::decode(const cf32* cells, float noiseVar, std::vector<uint8_t>& payload, int* iters) const {
    if (!ok_) return false;
    std::vector<float> llr;
    std::vector<uint8_t> hard;
    llrs(cells, noiseVar, llr);
    if (!decodeLlr(llr, hard, iters)) {
        DIAG_DEBUG_EVERY(929266, 5.0, "An ATSC 3.0 FEC block did not converge in LDPC decoding (rate %d/15), so the block is lost.", cfg_.rate15);
        return false;
    }
    return finish(hard, payload);
}

// One code word from float LLRs. Type B codes on the quasi-cyclic decoder of dect2::LdpcCode with the two-minimum correction (8-bit first for the
// high rates of the small constellations, which falls back to float itself); Type A on the general decoder, also with the correction. Against the
// layered 8-bit offset min-sum and the plain float fallback this gains 0.2 to 0.4 dB (16200 rate 8/15 at 1.4 dB on an ideal channel: 1 failed word
// of 30 instead of 29) and runs far faster than the general float decoder.
bool Bicm::decodeLlr(const std::vector<float>& llr, std::vector<uint8_t>& hard, int* iters) const {
    DECT2_STAGE("a3.ldpc");
    if (const dect2::LdpcCode* qc = qcCode(cfg_.nInner, cfg_.rate15)) {
        const float a = qcAlpha(cfg_.nInner, cfg_.rate15);
        int it = 0;
        const bool ok = cfg_.rate15 >= 10 && cfg_.bitsPerCell <= 4 ? qc->decodeFast8(llr, 50, hard, &it, a, true) : qc->decodeFast(llr, 50, hard, &it, a, true);
        if (iters) *iters = it;
        return ok;
    }
    return ldpcCode(cfg_.nInner, cfg_.rate15).decode(llr, 60, hard, iters, typeAAlpha(cfg_.nInner, cfg_.rate15), true);
}

void Bicm::decodeBatch(const std::vector<const cf32*>& cells, float noiseVar, std::vector<std::vector<uint8_t>>& payload, std::vector<char>& ok,
                       const std::vector<const float*>* weights) const {
    const int nb = (int)cells.size();
    auto wOf = [&](int b) -> const float* { return weights && (size_t)b < weights->size() ? (*weights)[(size_t)b] : nullptr; };
    payload.assign((size_t)nb, {});
    ok.assign((size_t)nb, 0);
    if (!ok_ || nb == 0 || nb > kMaxBlocks) return;
    const size_t n = (size_t)cfg_.nInner;
    if (const dect2::LdpcCode* qc = qcCode(cfg_.nInner, cfg_.rate15)) {
        // Type B: on the GPU in one batch when it is on and worth it (gpu_policy.h; the words it fails on go to the CPU decoder below), else word by word
        // on the quasi-cyclic decoder (decodeLlr)
        std::vector<float> llr;
        std::vector<uint8_t> hard;
        std::vector<uint8_t> gHard, gOk;
        const int mode = gpupol::liveMode(gpupol::Atsc3);
        static const bool noGpu = getenv("DECT2_NOGPU") != nullptr;
        // Auto: a batch of 12 or more words (a GPU round trip is a fixed cost; docs/GPU-AUDIT-3.7.md has the measured crossover)
        const bool wantGpu = !noGpu && mode != 0 && (mode == 1 || nb >= 12) && GpuLdpc::instance().available();
        if (wantGpu) {
            std::vector<float> all((size_t)nb * (size_t)cfg_.nInner);
            for (int b = 0; b < nb; b++) {
                llrs(cells[(size_t)b], noiseVar, llr, wOf(b));
                if (llr.size() != (size_t)cfg_.nInner) { all.clear(); break; }
                std::copy(llr.begin(), llr.end(), all.begin() + (size_t)b * (size_t)cfg_.nInner);
            }
            std::vector<int> it((size_t)nb);
            gHard.resize((size_t)nb * (size_t)cfg_.nInner); gOk.resize((size_t)nb);
            // give up on a word with more than 1/2 of its checks failing after 8 iterations, or more than 1/4 after 20
            static const int giveUp[4] = {8, 2, 20, 4};
            bool ran = false;
            if (!all.empty()) {
                DECT2_STAGE("a3.ldpc");
                ran = GpuLdpc::instance().decode(*qc, all.data(), nb, 50, gHard.data(), gOk.data(), it.data(), qcAlpha(cfg_.nInner, cfg_.rate15), true, giveUp);
            }
            if (ran) gpupol::reportGpu(gpupol::Atsc3, true);
            else {
                gOk.clear();
                gpupol::reportGpu(gpupol::Atsc3, false);
                DIAG_DEBUG_EVERY(998925, 10.0, "The GPU LDPC decoder refused a batch of %d ATSC 3.0 FEC blocks, so the CPU decodes them instead.", nb);
            }
        } else gpupol::reportGpu(gpupol::Atsc3, false);
        const bool gpuRan = !gOk.empty();
        for (int b = 0; gpuRan && b < nb; b++) {
            if (gOk[(size_t)b]) {
                hard.assign(gHard.begin() + (size_t)b * (size_t)cfg_.nInner, gHard.begin() + (size_t)(b + 1) * (size_t)cfg_.nInner);
                ok[(size_t)b] = finish(hard, payload[(size_t)b]);
            }
        }
        // a GPU with the same check rule has already done what the CPU would: its failures stay failed
        if (gpuRan && GpuLdpc::instance().boxCorrKernels()) return;

        // 16 words side by side in 16-bit integers, where the processor can
        static const bool noQ16 = getenv("DECT2_ATSC3_NOQ16") != nullptr;
        if (!noQ16 && dect2_ldpc_q16_available()) {
            std::vector<int> open;
            for (int b = 0; b < nb; b++)
                if (!ok[(size_t)b]) open.push_back(b);
            if (open.empty()) return;
            std::vector<float> all(open.size() * n);
            double sum = 0;
            for (size_t j = 0; j < open.size(); j++) {
                llrs(cells[(size_t)open[j]], noiseVar, llr, wOf(open[j]));
                std::copy(llr.begin(), llr.end(), all.begin() + j * n);
                for (float v : llr) sum += std::fabs(v);
            }
            const float mean = (float)(sum / (double)all.size());
            if (mean > 0) {
                const std::vector<int>& start = qc->chkStart();
                const std::vector<int>& var = qc->chkVar();
                const int nc = (int)start.size() - 1, edges = start.back();
                std::vector<uint8_t> bits(all.size()), conv(open.size());
                std::vector<int32_t> its(open.size()), bad(open.size());
                std::vector<int16_t> work(n * 16 + (size_t)nc * 48 + (size_t)edges);
                int32_t err;
                {
                    DECT2_STAGE("a3.ldpc");
                    err = dect2_ldpc_layered_q16(all.data(), (int32_t)open.size(), cfg_.nInner, nc, edges, start.data(), var.data(), 50,
                                                 qcAlpha(cfg_.nInner, cfg_.rate15), 1024.f / mean, 1, 8, (int32_t)std::lround(0.36 * nc), 0,
                                                 bits.data(), conv.data(), its.data(), bad.data(), work.data());
                }
                if (err == 0) {
                    for (size_t j = 0; j < open.size(); j++) {
                        if (!conv[j]) continue;
                        hard.assign(bits.begin() + j * n, bits.begin() + (j + 1) * n);
                        ok[(size_t)open[j]] = finish(hard, payload[(size_t)open[j]]);
                    }
                    return;
                }
            }
        }

        // word by word, in an order that samples the whole batch early (0, 8, 4, 12, ...). When more than a quarter of 16 words have failed and
        // not one has decoded, the batch is hopeless and the rest is not tried.
        bool any = std::find(ok.begin(), ok.end(), (char)1) != ok.end();
        int failures = 0;
        for (int i = 0; i < kMaxBlocks && (any || failures * 4 <= kMaxBlocks); i++) {
            const int b = ((i & 1) << 3) | ((i & 2) << 1) | ((i & 4) >> 1) | ((i & 8) >> 3);
            if (b >= nb || ok[(size_t)b]) continue;
            llrs(cells[(size_t)b], noiseVar, llr, wOf(b));   // the CPU decoder: no GPU, or the GPU did not converge on this word (it also has the 8-bit first pass)
            ok[(size_t)b] = decodeLlr(llr, hard) && finish(hard, payload[(size_t)b]);
            if (ok[(size_t)b]) any = true;
            else failures++;
        }
        return;
    }
    // Type A: all words at once in 8 bits. Steps of 1/2 of an LLR: steps of 1 cost 1 to 1.5 dB.
    std::vector<float> llr;
    std::vector<int8_t> q((size_t)nb * n);
    std::vector<const int8_t*> in((size_t)nb);
    for (int b = 0; b < nb; b++) {
        llrs(cells[(size_t)b], noiseVar, llr, wOf(b));
        int8_t* out = q.data() + (size_t)b * n;
        for (size_t i = 0; i < n; i++) out[i] = (int8_t)std::lround(std::min(31.f, std::max(-31.f, 2.f * llr[i])));
        in[(size_t)b] = out;
    }
    std::vector<std::vector<uint8_t>> hard;
    std::vector<char> good;
    {
        DECT2_STAGE("a3.ldpc");
        ldpcCode(cfg_.nInner, cfg_.rate15).decodeBatch(in, 40, hard, good);
    }
    // a few failures get a second try in float; many of them mean a signal too weak for that to help
    const int failed = (int)std::count(good.begin(), good.end(), (char)0);
    if (failed * 4 <= nb) {
        for (int b = 0; b < nb; b++) {
            if (good[(size_t)b]) continue;
            llrs(cells[(size_t)b], noiseVar, llr, wOf(b));
            good[(size_t)b] = decodeLlr(llr, hard[(size_t)b]);
        }
    }
    for (int b = 0; b < nb; b++)
        if (good[(size_t)b]) ok[(size_t)b] = finish(hard[(size_t)b], payload[(size_t)b]);
}

} // namespace atsc3
} // namespace dect2
