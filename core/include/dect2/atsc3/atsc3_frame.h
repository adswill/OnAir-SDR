// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATSC 3.0 physical layer frame, after the bootstrap: the Preamble and one subframe. buildFrame() makes a frame from baseband packets (for
// tests and simulations); decodeFrame() reads the Preamble, finds the PLPs described by L1-Detail, and returns the payload of their
// baseband packets. Further subframes, MIMO and LDM on the transmit side are not part of this version (the receiver decodes the Core layer of an
// LDM signal). The Hybrid Time Interleaver with inter-subframe interleaving and L1-Detail additional parity can be generated and decoded.
#pragma once
#include "atsc3_bicm.h"
#include "atsc3_cellmux.h"
#include "atsc3_preamble.h"
#include "atsc3_ti.h"
#include <map>
#include <vector>

namespace dect2 {
namespace atsc3 {

struct FramePlp {
    int id = 0;
    int fecType = 0;      // L1D_plp_fec_type: 0 BCH+16K, 1 BCH+64K, 2 CRC+16K, 3 CRC+64K, 4 16K only, 5 64K only
    int mod = 2;          // L1D_plp_mod: 0 QPSK .. 5 4096QAM
    int cod = 6;          // L1D_plp_cod: 0 = 2/15 .. 11 = 13/15
    std::vector<std::vector<uint8_t>> bbPackets;   // transmit side: whole baseband packets (header included), Kpayload / 8 bytes each
    // Transmit side, hybrid time interleaver with inter-subframe interleaving (A/322 7.1.5): tiMode 2 (L1D_plp_TI_mode = 10) with htiNiu subframes
    // per interleaving frame (L1D_plp_HTI_num_ti_blocks + 1), at most htiNumFecBlocksMax FEC blocks per interleaving frame. The baseband packets of a
    // frame are the FEC blocks of the interleaving frame that begins in its subframe. The interleavers' state lives in FrameTxState.
    int tiMode = 0;
    int htiNiu = 1, htiNumFecBlocksMax = 1;
    bool htiCellInterleaver = false;
};

// What the transmit side keeps from frame to frame: the convolutional delay lines of the PLPs in inter-subframe HTI, by PLP id.
struct FrameTxState {
    std::map<int, HtiInterTx> hti;
};

BicmConfig plpBicm(const FramePlp& p);   // from the L1-Detail fields; nInner = 0 when the combination is not supported

// Layered division multiplexing (A/322 6.4): what the receiver of the Core layer needs. The sent cell is beta (core + alpha enhanced).
struct LdmCore {
    bool on = false;
    double alpha2 = 0, beta = 1;
};
// L1D_plp_ldm_injection_level in dB (A/322 Table 9.24), -1 for a reserved value.
double ldmInjectionDb(int code);
// On when `plp` is a Core PLP with an Enhanced PLP of the subframe on some of its cells.
LdmCore ldmCoreOf(const L1DetailSubframe& sf, const L1DetailPlp& plp);
// Brings a received cell to the Core constellation, the Enhanced layer counting as noise; `weight` (optional) is its channel state.
void ldmCoreCell(const LdmCore& l, cf32& cell, double& noise, float* weight);

struct FrameSetup {
    Bootstrap bs;                  // preamble_structure selects the Preamble
    int preambleSymbols = 1;
    int preambleReduced = 2;       // L1B_preamble_reduced_carriers (used when there are several Preamble symbols)
    int l1DetailMode = 3;          // FEC mode of L1-Detail, 1..7
    int fftCode = 0, reduced = 0, guardCode = 1, spPattern = 4, spBoost = 1;
    int numSymbols = 40;           // data and boundary symbols of the subframe
    bool sbsFirst = true, sbsLast = true;
    int sbsNullCells = 0;
    bool freqInterleaver = true;
    // L1B_L1_Detail_additional_parity_mode (0 none, 1 or 2): every frame carries the additional parity of the next frame's L1-Detail. The L1-Detail of
    // the next frame must be as long as this one's (buildFrame fails otherwise).
    int l1ApMode = 0;
};

// The frame as samples at the frame's sample rate: Preamble, then the subframe. Fails (empty result) when the PLPs do not fit.
// `st`: the transmit state, needed for PLPs with time interleaving across subframes (frames must be built in order, with the same state).
// `nextPlps`: the PLPs of the frame that follows, from which the additional parity of its L1-Detail is made when s.l1ApMode > 0 (nullptr: the
// next frame has the same L1-Detail as this one, which holds without time interleaving across subframes).
std::vector<cf32> buildFrame(const FrameSetup& s, const std::vector<FramePlp>& plps, L1Basic* l1Out = nullptr, int* freeCells = nullptr, FrameTxState* st = nullptr,
                             const std::vector<FramePlp>* nextPlps = nullptr);

struct PlpResult {
    int id = 0;
    int blocks = 0, blocksOk = 0;
    std::vector<std::vector<uint8_t>> packets;   // the decoded baseband packets (header included), only those that decoded
    std::vector<bool> ok;                         // per block: decoded
    // With the Convolutional Time Interleaver the cells are not decoded here: the de-interleaver's state spans frames, so the receiver does it.
    bool cti = false;
    std::vector<cf32> cells;                      // this subframe's cells of such a PLP
    std::vector<float> cellW;                     // their channel state weights, |h|^2 / mean |h|^2 (empty: none; 4.1)
    // A PLP in HTI with inter-subframe interleaving (A/322 7.1.5.5): this subframe's cells (in `cells`, `cellW`, `noise`) wait for the receiver,
    // which keeps the last subframes and de-interleaves the interleaving frame that this one completes (Atsc3Receiver::runHtiInter).
    bool htiInter = false;
    L1DetailPlp hti;                              // its L1-Detail fields
    float noise = 0.1f;                           // noise per cell of `cells`, `head` and `tail`
    int ctiRows = 0, ctiStartRow = 0, ctiFecBlockStart = 0;
    FramePlp cfg;                                 // id, FEC type, modulation and code rate
    // Without time interleaving FEC blocks run on from frame to frame: `head` ends the last block of the frame before, `tail` begins a block
    // that the next frame ends. The receiver joins them.
    bool straddle = false;
    std::vector<cf32> head, tail;
    std::vector<float> headW, tailW;              // their channel state weights (empty: none)
    int skipped = 0;                              // blocks not tried because the probe found none that decoded
    bool leftOut = false;                         // not decoded because the plan says so
};

// What decodeFrame may save: PLPs of which only a few blocks are tried first, and PLPs not decoded at all.
struct DecodePlan {
    struct Probe {
        int id = 0, blocks = 0;
    };
    std::vector<Probe> probe;
    uint64_t leftOut = 0;                         // bit n: PLP n
    int probeBlocks(int id) const {
        for (const Probe& p : probe)
            if (p.id == id) return p.blocks;
        return 0;
    }
    bool isLeftOut(int id) const { return id >= 0 && id < 64 && ((leftOut >> id) & 1); }
};

// Decodes FEC blocks of one PLP and adds them to `pr`, in order. `weights` (optional): one vector per block. With `probe` > 0 only that many
// blocks, spread over the set, are tried first; when none decodes the others are left.
void decodeFecBlocks(const Bicm& bicm, const std::vector<std::vector<cf32>>& blocks, float noise, const std::vector<std::vector<float>>* weights, int probe, int threads,
                     PlpResult& pr);

struct FrameResult {
    PreambleResult preamble;
    bool ok = false;
    std::vector<PlpResult> plps;
    SubframeParams subframe;
    DecodePlan plan;                              // the plan that was used
    float noiseVar = 0;                           // noise per data cell of the first subframe at unit cell power (SNR = 1 / noiseVar)
};

// `prevAp`: the additional parity of this frame's L1-Detail that the frame before carried (FrameResult::preamble.ap of that frame); it is used
// when the L1-Detail does not decode without it.
FrameResult decodeFrame(const cf32* x, size_t n, const Bootstrap& bs, const DecodePlan* plan = nullptr, const L1ApInput* prevAp = nullptr);

// Length of the frame after the bootstrap in samples at the frame's rate: the Preamble and every subframe (from L1; time-aligned excess
// samples are not included). 0 when the parameters are not valid.
size_t frameLengthSamples(const Bootstrap& bs, const L1Basic& l1, const L1Detail& d);

} // namespace atsc3
} // namespace dect2
