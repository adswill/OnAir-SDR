// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M bit-level multilevel coding mapper, transmit side and the receiver-side soft demapper interface.
//
// Cell label (from qamMap in ofdm.h): bits [0, bps/2) are the I axis MSB first, bits [bps/2, bps) the Q axis. Label bit level b
// of an axis (0 = MSB = sign, most reliable) sits at position b (I) and bps/2 + b (Q). A level owns axisBits consecutive
// levels from axisBitOffset; its bit stream walks the slot's cells in order and, per cell, takes the I bits of its levels
// (ascending) and then the Q bits. Each level's information bits are cut into `codewords` blocks, LDPC encoded
// (LdpcLong(kb, Z), seed fixed per level) and followed by zero filler up to the level's bit count.
//
// Receiver use (per slot): 1) demodulate the frame with OfdmReceiver; 2) for level 0 call levelLlrFromFrame (or demapLevelSic with
// no known bits), decodeLevel; 3) for level l > 0 either levelLlrFromFrame again (no cancellation, <1 dB worse) or re-encode the
// decoded lower levels with levelBits() and call demapLevelSic with those bits, then decodeLevel.
#pragma once
#include "dect2/kaalm/ldpc_long.h"
#include "dect2/kaalm/profile.h"
#include <functional>
#include <memory>
#include <vector>

namespace dect2::kaalm {

// Balanced pseudo-random assignment of the layout's data cells (in code-cell order) to slots: slot of cell j. Deterministic.
std::vector<uint8_t> slotOfCells(size_t numCells, int slots);

class MultilevelMapper {
public:
    // Throws std::invalid_argument for a slot outside the profile.
    MultilevelMapper(const BroadcastProfile& p, int slot);
    const BroadcastProfile& profile() const { return p_; }
    int slot() const { return slot_; }
    const std::vector<LevelPlan>& levels() const { return plan_; }
    size_t cells() const { return cellIdx_.size(); }
    const std::vector<uint32_t>& cellIndices() const { return cellIdx_; }   // slot cell i -> index into OfdmLayout::cells()

    // ---- transmit ----
    // info[level]: exactly levels()[level].infoBytes bytes (shorter is zero padded). Writes the slot's cells into frameBits
    // (size layout bitsPerFrame, bits 0/1; other slots' cells are left untouched).
    void encode(const std::vector<std::vector<uint8_t>>& info, std::vector<uint8_t>& frameBits) const;
    // The coded bit stream of one level (codewords + filler, bitsAvail bits): used by SIC at the receiver and by tests.
    std::vector<uint8_t> levelBits(int level, const std::vector<uint8_t>& infoBytes) const;

    // ---- receive ----
    // Level soft bits (positive = bit 0, bitsAvail values) picked out of the whole-frame LLR vector of OfdmReceiver (no cancellation).
    std::vector<float> levelLlrFromFrame(int level, const std::vector<float>& frameLlr) const;
    // Soft demap one level from equalised cells (OfdmFrame::eqCells, code-cell order, all slots) with cancellation of lower
    // levels: lowerBits[l] is the coded bit stream (levelBits layout) of every level l < `level`, already decided. noiseVar is the
    // complex noise variance per equalised cell (unit-power cells: 10^(-snrDb/10)). Exact max-log.
    // cellNoiseVar (OfdmFrame::cellNoiseVar, code-cell order) gives every cell its own noise variance (a cell in a fade is noisier
    // than the average): without it the faded cells would be trusted as much as the clean ones and the level fails.
    std::vector<float> demapLevelSic(int level, const std::vector<cf>& eqCells, float noiseVar,
                                     const std::vector<std::vector<uint8_t>>& lowerBits,
                                     const std::vector<float>* cellNoiseVar = nullptr) const;
    struct LevelDecode {
        std::vector<uint8_t> infoBytes;   // infoBytes of the level (best effort when not all codewords converged)
        std::vector<uint8_t> hardBits;    // decided coded bit stream (bitsAvail bits, filler = 0): feeds the next level's cancellation
        int codewordsOk = 0;              // codewords whose syndrome checked
        int codewords = 0;
        bool allOk() const { return codewordsOk == codewords; }
    };
    LevelDecode decodeLevel(int level, const std::vector<float>& levelLlr, int maxIter = 40) const;
    // The slot's cells whose full label is certain once levels 0..levelsDone-1 are decided: the remaining bits are sliced from the
    // equalised cell and only a cell whose both axes lie within `confidence` of the constellation spacing from their point counts.
    // cells / known are sized like eqCells (other slots' cells stay unknown): the input of OfdmReceiver::demodulateFrameAided.
    void knownCells(int levelsDone, const std::vector<cf>& eqCells, const std::vector<std::vector<uint8_t>>& lowerBits, float confidence,
                    std::vector<cf>& cells, std::vector<uint8_t>& known) const;

private:
    BroadcastProfile p_;
    int slot_;
    std::vector<LevelPlan> plan_;
    std::vector<uint32_t> cellIdx_;
    int bps_ = 2;
    std::vector<std::shared_ptr<LdpcLong>> codes_;
    std::vector<std::vector<uint8_t>> white_;   // per level: whitening bits XORed onto the coded stream on its way to the cells
    uint32_t levelSeed(int level) const { return 0xC0FFEEu + (uint32_t)level; }
};

// ---- successive decoding of one slot ------------------------------------------------------------------------------
struct SlotDecodeOptions {
    bool perCellNoise = true;     // weight every cell by its own noise variance (false reproduces the old flat weighting)
    int aidedPasses = 1;          // after a decoded level re-estimate the channel with the decoded cells as extra pilots (0 = never)
    float aidConfidence = 0.2f;   // see MultilevelMapper::knownCells
    int timeHalf = 2, freqHalf = 4;
};
struct SlotDecode {
    MultilevelMapper::LevelDecode lv[kMaxLevels];
    int levelsRun = 0;
    bool ok[kMaxLevels] = {};
    int aidedPassesUsed = 0;
    OfdmFrame frame;              // the frame the last level was demapped from (refined when aided passes ran)
};
// Decode levels 0..maxLevel-1 of the slot of `m` from a demodulated frame. A level is demapped with the decided bits of the lower
// levels when all of them converged, otherwise from the plain soft bits. refine(aid) returns the frame demodulated again with the
// aid (OfdmStream::refine); it may be empty to switch the aided passes off.
SlotDecode decodeSlotLevels(const MultilevelMapper& m, const OfdmFrame& fr, int maxLevel, const SlotDecodeOptions& opt,
                            const std::function<OfdmFrame(const OfdmAid&)>& refine);

}  // namespace dect2::kaalm
