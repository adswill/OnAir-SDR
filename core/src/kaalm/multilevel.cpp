// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/multilevel.h"
#include "dect2/kaalm/rxprof.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dect2::kaalm {

std::vector<uint8_t> slotOfCells(size_t numCells, int slots) {
    std::vector<uint8_t> r(numCells, 0);
    if (slots <= 1) return r;
    uint64_t s = 0x4B41414D534C4F54ull;   // xorshift stream, fixed
    if (slots == 2) {
        for (size_t i = 0; i + 1 < numCells; i += 2) {
            s ^= s << 13; s ^= s >> 7; s ^= s << 17;
            const bool swap = (s >> 20) & 1;
            r[i] = swap ? 1 : 0;
            r[i + 1] = swap ? 0 : 1;
        }
        return r;
    }
    // N slots: every run of N consecutive cells holds each slot once, in a pseudo-random order (the cells of one slot are spread
    // evenly over the frame, which the time/frequency interleaving wants); the last partial run takes the first slots of a shuffle,
    // so slots differ by at most one cell.
    std::vector<uint8_t> perm((size_t)slots);
    for (size_t i = 0; i < numCells; i += (size_t)slots) {
        for (int k = 0; k < slots; k++) perm[k] = (uint8_t)k;
        for (int k = slots - 1; k > 0; k--) {
            s ^= s << 13; s ^= s >> 7; s ^= s << 17;
            std::swap(perm[k], perm[(s >> 20) % (uint64_t)(k + 1)]);
        }
        for (int k = 0; k < slots && i + (size_t)k < numCells; k++) r[i + k] = perm[k];
    }
    return r;
}

MultilevelMapper::MultilevelMapper(const BroadcastProfile& p, int slot) : p_(p), slot_(slot) {
    if (slot < 0 || slot >= p.slots) throw std::invalid_argument("kaalm: slot");
    const ProfileBudget b = computeBudget(p);
    plan_ = b.slots[slot].levels;
    bps_ = p.bitsPerCell();
    const std::vector<uint8_t> so = slotOfCells(b.dataCells, p.slots);
    for (size_t j = 0; j < so.size(); j++) if (so[j] == slot) cellIdx_.push_back((uint32_t)j);
    for (const auto& lp : plan_) {
        codes_.push_back(std::make_shared<LdpcLong>(lp.kb, lp.Z, levelSeed(lp.level)));
        // whitening of the coded bits: an unused payload (0xFF filler, zero filler bits) would otherwise map every carrier to the same
        // constellation point, which piles the carriers up into a pulse and the clipper then destroys the symbol
        std::vector<uint8_t> w(lp.bitsAvail);
        uint64_t x = 0x9E3779B97F4A7C15ull ^ ((uint64_t)(lp.level + 1) * 0xBF58476D1CE4E5B9ull);
        for (auto& b : w) { x ^= x << 13; x ^= x >> 7; x ^= x << 17; b = (uint8_t)((x >> 29) & 1); }
        white_.push_back(std::move(w));
    }
}

std::vector<uint8_t> MultilevelMapper::levelBits(int level, const std::vector<uint8_t>& infoBytes) const {
    const LevelPlan& lp = plan_.at(level);
    std::vector<uint8_t> out(lp.bitsAvail, 0);
    std::vector<uint8_t> info(lp.k), cw(lp.n);
    for (int c = 0; c < lp.codewords; c++) {
        for (int i = 0; i < lp.k; i++) {
            const size_t bit = (size_t)c * lp.k + i;
            const size_t byte = bit >> 3;
            info[i] = (bit < lp.infoBytes * 8 && byte < infoBytes.size()) ? (infoBytes[byte] >> (7 - (bit & 7))) & 1 : 0;
        }
        codes_[level]->encode(info.data(), cw.data());
        std::copy(cw.begin(), cw.end(), out.begin() + (size_t)c * lp.n);
    }
    return out;
}

void MultilevelMapper::encode(const std::vector<std::vector<uint8_t>>& info, std::vector<uint8_t>& frameBits) const {
    const int h = bps_ / 2;
    for (size_t l = 0; l < plan_.size(); l++) {
        const LevelPlan& lp = plan_[l];
        const std::vector<uint8_t> bits = levelBits((int)l, l < info.size() ? info[l] : std::vector<uint8_t>());
        size_t pos = 0;
        for (size_t i = 0; i < cellIdx_.size(); i++) {
            const size_t base = (size_t)cellIdx_[i] * bps_;
            for (int axis = 0; axis < 2; axis++)
                for (int b = 0; b < lp.axisBits; b++) { frameBits[base + axis * h + lp.axisBitOffset + b] = bits[pos] ^ white_[l][pos]; pos++; }
        }
    }
}

std::vector<float> MultilevelMapper::levelLlrFromFrame(int level, const std::vector<float>& frameLlr) const {
    const LevelPlan& lp = plan_.at(level);
    const int h = bps_ / 2;
    std::vector<float> out(lp.bitsAvail);
    size_t pos = 0;
    for (size_t i = 0; i < cellIdx_.size(); i++) {
        const size_t base = (size_t)cellIdx_[i] * bps_;
        for (int axis = 0; axis < 2; axis++)
            for (int b = 0; b < lp.axisBits; b++) { const float v = frameLlr[base + axis * h + lp.axisBitOffset + b]; out[pos] = white_[level][pos] ? -v : v; pos++; }
    }
    return out;
}

namespace {
// PAM amplitudes of one axis for an m-bit axis label (MSB first), taken from qamMap so the labelling cannot drift.
std::vector<float> axisTable(int m) {
    std::vector<float> t(1u << m);
    const int bps = 2 * m;
    for (unsigned lab = 0; lab < (1u << m); lab++) {
        uint8_t bits[6] = {};
        for (int b = 0; b < m; b++) bits[b] = (lab >> (m - 1 - b)) & 1;
        t[lab] = qamMap(bits, bps).real();
    }
    return t;
}
}  // namespace

std::vector<float> MultilevelMapper::demapLevelSic(int level, const std::vector<cf>& eqCells, float noiseVar,
                                                   const std::vector<std::vector<uint8_t>>& lowerBits,
                                                   const std::vector<float>* cellNoiseVar) const {
    const LevelPlan& lp = plan_.at(level);
    const int m = bps_ / 2;
    const std::vector<float> tab = axisTable(m);
    std::vector<size_t> pos(level, 0);
    std::vector<float> out(lp.bitsAvail);
    size_t o = 0;
    for (size_t i = 0; i < cellIdx_.size(); i++) {
        const cf y = eqCells[cellIdx_[i]];
        const float inv = 1.f / std::max(cellNoiseVar && cellNoiseVar->size() == eqCells.size() ? (*cellNoiseVar)[cellIdx_[i]] : noiseVar, 1e-9f);
        unsigned prefix[2] = {0, 0};   // label bits of the lower levels per axis
        for (int l = 0; l < level; l++)
            for (int axis = 0; axis < 2; axis++)
                for (int b = 0; b < plan_[l].axisBits; b++) { prefix[axis] = (prefix[axis] << 1) | ((lowerBits[l][pos[l]] ^ white_[l][pos[l]]) & 1); pos[l]++; }
        const int known = lp.axisBitOffset;
        const unsigned freeBits = (unsigned)(m - known);
        for (int axis = 0; axis < 2; axis++) {
            const float v = axis == 0 ? y.real() : y.imag();
            for (int b = 0; b < lp.axisBits; b++) {
                const int bitIdx = known + b;
                float d0 = 1e30f, d1 = 1e30f;
                for (unsigned rest = 0; rest < (1u << freeBits); rest++) {
                    const unsigned lab = (prefix[axis] << freeBits) | rest;
                    const float d = (v - tab[lab]) * (v - tab[lab]);
                    if ((lab >> (m - 1 - bitIdx)) & 1) d1 = std::min(d1, d); else d0 = std::min(d0, d);
                }
                out[o] = (d1 - d0) * inv * (white_[level][o] ? -1.f : 1.f);   // axis noise variance is noiseVar / 2; positive = bit 0
                o++;
            }
        }
    }
    return out;
}

MultilevelMapper::LevelDecode MultilevelMapper::decodeLevel(int level, const std::vector<float>& llr, int maxIter) const {
    const LevelPlan& lp = plan_.at(level);
    LevelDecode r;
    r.codewords = lp.codewords;
    r.infoBytes.assign(lp.infoBytes, 0);
    r.hardBits.assign(lp.bitsAvail, 0);
    std::vector<uint8_t> hard(lp.n);
    for (int c = 0; c < lp.codewords; c++) {
        const auto res = codes_[level]->decode(llr.data() + (size_t)c * lp.n, nullptr, hard.data(), maxIter);
        if (res.converged) r.codewordsOk++;
        std::copy(hard.begin(), hard.end(), r.hardBits.begin() + (size_t)c * lp.n);
        for (int i = 0; i < lp.k; i++) {
            const size_t bit = (size_t)c * lp.k + i;
            if (bit < lp.infoBytes * 8 && hard[i]) r.infoBytes[bit >> 3] |= (uint8_t)(0x80 >> (bit & 7));
        }
    }
    return r;
}

void MultilevelMapper::knownCells(int levelsDone, const std::vector<cf>& eqCells, const std::vector<std::vector<uint8_t>>& lowerBits,
                                  float confidence, std::vector<cf>& cells, std::vector<uint8_t>& known) const {
    const int m = bps_ / 2;
    const std::vector<float> tab = axisTable(m);
    std::vector<float> sorted(tab);
    std::sort(sorted.begin(), sorted.end());
    const float spacing = sorted.size() > 1 ? sorted[1] - sorted[0] : 1.f;
    cells.assign(eqCells.size(), cf(0, 0));
    known.assign(eqCells.size(), 0);
    std::vector<size_t> pos(levelsDone, 0);
    int known0 = 0;
    for (int l = 0; l < levelsDone; l++) known0 += plan_[l].axisBits;
    const unsigned freeBits = (unsigned)(m - known0);
    for (size_t i = 0; i < cellIdx_.size(); i++) {
        unsigned prefix[2] = {0, 0};
        for (int l = 0; l < levelsDone; l++)
            for (int axis = 0; axis < 2; axis++)
                for (int b = 0; b < plan_[l].axisBits; b++) { prefix[axis] = (prefix[axis] << 1) | ((lowerBits[l][pos[l]] ^ white_[l][pos[l]]) & 1); pos[l]++; }
        const cf y = eqCells[cellIdx_[i]];
        float pt[2];
        bool sure = true;
        for (int axis = 0; axis < 2; axis++) {
            const float v = axis == 0 ? y.real() : y.imag();
            float best = 1e30f, bp = 0;
            for (unsigned rest = 0; rest < (1u << freeBits); rest++) {
                const unsigned lab = (prefix[axis] << freeBits) | rest;
                const float d = std::fabs(v - tab[lab]);
                if (d < best) { best = d; bp = tab[lab]; }
            }
            pt[axis] = bp;
            if (best > confidence * spacing) sure = false;
        }
        if (sure) { cells[cellIdx_[i]] = cf(pt[0], pt[1]); known[cellIdx_[i]] = 1; }
    }
}

SlotDecode decodeSlotLevels(const MultilevelMapper& m, const OfdmFrame& fr0, int maxLevel, const SlotDecodeOptions& opt,
                            const std::function<OfdmFrame(const OfdmAid&)>& refine) {
    SlotDecode r;
    r.frame = fr0;
    maxLevel = std::min<int>(maxLevel, (int)m.levels().size());
    std::vector<std::vector<uint8_t>> lower;
    bool lowerOk = true;
    for (int l = 0; l < maxLevel; l++) {
        const OfdmFrame& fr = r.frame;
        const float nv = std::pow(10.f, -fr.snrDb / 10.f);
        std::vector<float> llr;
        {
            rxprof::RxStage st(rxprof::Llr);
            llr = (l == 0 || !lowerOk) ? m.levelLlrFromFrame(l, fr.llr)
                                       : m.demapLevelSic(l, fr.eqCells, nv, lower, opt.perCellNoise ? &fr.cellNoiseVar : nullptr);
        }
        {
            rxprof::RxStage st(rxprof::Ldpc);
            r.lv[l] = m.decodeLevel(l, llr);
        }
        r.ok[l] = r.lv[l].allOk();
        r.levelsRun = l + 1;
        lowerOk = lowerOk && r.ok[l];
        lower.push_back(r.lv[l].hardBits);
        if (lowerOk && l + 1 < maxLevel && refine && r.aidedPassesUsed < opt.aidedPasses) {
            OfdmAid aid;
            std::vector<cf> cells;
            std::vector<uint8_t> known;
            m.knownCells(l + 1, fr.eqCells, lower, opt.aidConfidence, cells, known);
            aid.cells = &cells;
            aid.known = &known;
            aid.timeHalf = opt.timeHalf;
            aid.freqHalf = opt.freqHalf;
            aid.keepNoise = true;
            rxprof::RxStage stAid(rxprof::Aided);
            OfdmFrame nf = refine(aid);
            if (nf.eqCells.size() == fr.eqCells.size()) { r.frame = std::move(nf); r.aidedPassesUsed++; }
        }
    }
    return r;
}

}  // namespace dect2::kaalm
