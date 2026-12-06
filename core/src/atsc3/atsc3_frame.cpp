// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/diag.h"
#include "dect2/common/stage_prof.h"
#include "dect2/common/thread_name.h"
#include "dect2/atsc3/atsc3_frame.h"
#include "dect2/atsc3/atsc3_ldpc_q16.h"
#include "dect2/atsc3/atsc3_ti.h"
#include "dect2/atsc3/atsc3_bb.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <numeric>
#include <thread>

namespace dect2 {
namespace atsc3 {

BicmConfig plpBicm(const FramePlp& p) {
    BicmConfig c;
    c.nInner = 0;
    if (p.fecType < 0 || p.fecType > 5 || p.mod < 0 || p.mod > 5 || p.cod < 0 || p.cod > 11) return c;
    c.nInner = (p.fecType & 1) ? 64800 : 16200;
    c.outer = p.fecType <= 1 ? 0 : p.fecType <= 3 ? 1 : 2;
    c.bitsPerCell = 2 + 2 * p.mod;
    c.rate15 = 2 + p.cod;
    if (c.nInner == 16200 && c.bitsPerCell > 8) c.nInner = 0;
    return c;
}

double ldmInjectionDb(int code) {
    if (code < 0 || code > 30) return -1;
    return code <= 10 ? 0.5 * code : 6.0 + (code - 11);
}

LdmCore ldmCoreOf(const L1DetailSubframe& sf, const L1DetailPlp& plp) {
    LdmCore l;
    if (plp.layer != 0 || plp.size <= 0) return l;
    for (const auto& q : sf.plps) {
        if (q.layer != 1 || q.size <= 0 || q.start >= plp.start + plp.size || plp.start >= q.start + q.size) continue;
        const double db = ldmInjectionDb(q.ldmInjectionLevel);
        if (db < 0) continue;
        l.on = true;
        l.alpha2 = std::pow(10.0, -db / 10.0);
        l.beta = 1.0 / std::sqrt(1.0 + l.alpha2);
        break;
    }
    return l;
}

void ldmCoreCell(const LdmCore& l, cf32& cell, double& noise, float* weight) {
    if (!l.on) return;
    const double b2 = l.beta * l.beta, n = noise / b2 + l.alpha2;
    cell /= (float)l.beta;
    if (weight && *weight > 0 && noise > 0) *weight = (float)(n / (noise / (b2 * *weight) + l.alpha2));   // the cell's noise was noise / w
    noise = n;
}

static SubframeParams subframeFrom(const L1Basic& l1, const L1Detail& d) {
    SubframeParams s;
    s.fftSize = fftFromCode(l1.firstSubFftSize);
    s.cred = l1.firstSubReducedCarriers;
    s.guard = guardFromCode(l1.firstSubGuardInterval);
    s.spPattern = l1.firstSubScatteredPilotPattern;
    s.spBoost = l1.firstSubScatteredPilotBoost;
    s.numSymbols = l1.firstSubNumOfdmSymbols + 1;
    s.sbsFirst = l1.firstSubSbsFirst;
    s.sbsLast = l1.firstSubSbsLast;
    if (!d.subframes.empty()) {
        s.freqInterleaver = d.subframes[0].frequencyInterleaver;
        s.sbsNullCells = d.subframes[0].sbsNullCells;
    }
    s.fiOffset = l1.preambleNumSymbols + 1;   // the interleaver counts the Preamble symbols of the first subframe
    return s;
}

// One frame. `ap`: the additional parity cells of the next frame's L1-Detail to carry (null: none), `bitsOnly`: stops after the L1-Detail bits (returned
// in *l1BitsOut) are known, with the interleavers in `st` moved on, and returns one dummy cell on success.
static std::vector<cf32> buildFrameImpl(const FrameSetup& fs, const std::vector<FramePlp>& plps, L1Basic* l1Out, int* freeOut, FrameTxState* st, const std::vector<cf32>* ap,
                                        std::vector<uint8_t>* l1BitsOut, bool bitsOnly) {
    L1Basic l1;
    l1.preambleNumSymbols = fs.preambleSymbols - 1;
    l1.preambleReducedCarriers = fs.preambleSymbols > 1 ? fs.preambleReduced : 0;
    l1.l1DetailFecType = fs.l1DetailMode - 1;
    l1.firstSubFftSize = fs.fftCode; l1.firstSubReducedCarriers = fs.reduced; l1.firstSubGuardInterval = fs.guardCode;
    l1.firstSubNumOfdmSymbols = fs.numSymbols - 1; l1.firstSubScatteredPilotPattern = fs.spPattern; l1.firstSubScatteredPilotBoost = fs.spBoost;
    l1.firstSubSbsFirst = fs.sbsFirst; l1.firstSubSbsLast = fs.sbsLast;
    l1.numSubframes = 0;
    l1.l1DetailAdditionalParityMode = fs.l1ApMode;
    L1Detail d;
    L1DetailSubframe sf;
    sf.frequencyInterleaver = fs.freqInterleaver;
    sf.sbsNullCells = fs.sbsNullCells;
    for (auto& p : plps) {
        L1DetailPlp q;
        q.id = p.id; q.fecType = p.fecType; q.mod = p.mod; q.cod = p.cod; q.tiMode = p.tiMode == 2 ? 2 : 0; q.layer = 0; q.type = 0;
        if (q.tiMode == 2) {   // inter-subframe HTI: one TI block per interleaving frame spread over htiNiu subframes
            q.htiInterSubframe = 1; q.htiNumTiBlocks = std::max(1, p.htiNiu) - 1; q.htiNumFecBlocksMax = std::max(1, p.htiNumFecBlocksMax) - 1;
            q.htiNumFecBlocks.assign((size_t)std::max(1, p.htiNiu), 0);
            q.htiCellInterleaver = p.htiCellInterleaver ? 1 : 0;
        }
        sf.plps.push_back(q);
    }
    d.subframes = {sf};
    d.bsid = 0x1234;
    // sizes first: they do not depend on the PLP positions
    int sizeBytes = l1DetailSizeBytes(l1, d);
    l1.l1DetailSizeBytes = sizeBytes;
    const int apCells = l1DetailApCells(sizeBytes, fs.l1DetailMode, fs.l1ApMode);   // the next frame's L1-Detail is taken to be of this size
    if (ap && (int)ap->size() != apCells) {
        DIAG_DEBUG(334907, "An ATSC 3.0 frame cannot be built: the L1-Detail of the next frame needs %zu additional parity cells but this frame's L1-Detail makes room for %d, so no frame is produced.", ap->size(), apCells);
        return {};
    }
    l1.l1DetailTotalCells = l1DetailCells(sizeBytes, fs.l1DetailMode) + apCells;
    const int prefix = preambleLeftoverCells(fs.bs, l1);
    if (prefix < 0) {
        DIAG_DEBUG(524624, "An ATSC 3.0 frame cannot be built: the preamble leaves no room for the L1 signalling, so no frame is produced.");
        return {};
    }
    SubframeParams sp = subframeFrom(l1, d);
    sp.freqInterleaver = fs.freqInterleaver; sp.sbsNullCells = fs.sbsNullCells;
    const long total = subframeTotalCells(sp, prefix);
    // PLP cells and positions: one after the other, starting after the cells of the Preamble
    std::vector<std::pair<PlpAlloc, std::vector<cf32>>> placed;
    long pos = prefix;
    for (size_t i = 0; i < plps.size(); i++) {
        BicmConfig bc = plpBicm(plps[i]);
        Bicm bicm(bc);
        if (!bicm.ok()) {
            DIAG_DEBUG_EVERY(185531, 10.0, "An ATSC 3.0 frame cannot be built: PLP %d uses a modulation and code rate combination that is not supported, so no frame is produced.", plps[i].id);
            return {};
        }
        std::vector<cf32> cells;
        const bool hti = plps[i].tiMode == 2;
        if (hti && (!st || plps[i].bbPackets.empty())) {
            DIAG_DEBUG_EVERY(150238, 10.0, "An ATSC 3.0 frame cannot be built: PLP %d uses inter-subframe time interleaving but no transmit state or no FEC block was given, so no frame is produced.", plps[i].id);
            return {};
        }
        for (auto& pk : plps[i].bbPackets) {
            if ((int)pk.size() * 8 != bicm.kPayload()) {
                DIAG_DEBUG_EVERY(752567, 10.0, "An ATSC 3.0 frame cannot be built: a baseband packet of PLP %d has %zu bytes but its FEC block carries %d bits, so no frame is produced.", plps[i].id, pk.size(), bicm.kPayload());
                return {};
            }
            auto bits = bytesToBits(pk);
            bbScramble(bits);
            auto c = bicm.encode(bits);
            cells.insert(cells.end(), c.begin(), c.end());
        }
        if (hti) {   // cell interleaver, twisted block interleaver and convolutional delay line: the cells of this subframe
            const FramePlp& pl = plps[i];
            auto it = st->hti.find(pl.id);
            if (it != st->hti.end() && !it->second.matches(bicm.cells(), pl.htiNiu, pl.htiNumFecBlocksMax, pl.htiCellInterleaver, bc.bitsPerCell)) { st->hti.erase(it); it = st->hti.end(); }
            if (it == st->hti.end()) it = st->hti.emplace(pl.id, HtiInterTx(bicm.cells(), pl.htiNiu, pl.htiNumFecBlocksMax, pl.htiCellInterleaver, bc.bitsPerCell, bicm.constellation())).first;
            cells = it->second.push(cells, (int)pl.bbPackets.size());
            if (cells.empty()) {
                DIAG_DEBUG_EVERY(703821, 10.0, "An ATSC 3.0 frame cannot be built: PLP %d has %zu FEC blocks in its interleaving frame, more than the %d its L1 signalling allows, so no frame is produced.", pl.id, pl.bbPackets.size(), pl.htiNumFecBlocksMax);
                return {};
            }
            const std::vector<int> list = it->second.numFecList();
            for (size_t k = 0; k < list.size() && k < d.subframes[0].plps[i].htiNumFecBlocks.size(); k++) d.subframes[0].plps[i].htiNumFecBlocks[k] = list[k] - 1;
        }
        PlpAlloc a;
        a.start = (int)pos; a.size = (int)cells.size();
        d.subframes[0].plps[i].start = a.start; d.subframes[0].plps[i].size = a.size;
        pos += a.size;
        placed.push_back({a, cells});
    }
    if (pos > total) {
        DIAG_DEBUG(839353, "An ATSC 3.0 frame cannot be built: the PLPs need %ld cells but the subframe has room for %ld, so no frame is produced.", pos, total);
        return {};
    }
    if (freeOut) *freeOut = (int)(total - pos);
    if (bitsOnly) {
        if (l1BitsOut) *l1BitsOut = packL1Detail(l1, d, sizeBytes);
        return std::vector<cf32>(1);
    }
    auto all = multiplexSubframe(sp, prefix, placed);
    std::vector<cf32> leftover(all.begin(), all.begin() + prefix), active(all.begin() + prefix, all.end());
    int got = 0;
    auto pre = buildPreamble(fs.bs, l1, d, 1, &got, &leftover, ap, l1BitsOut);
    if (pre.empty() || got != prefix) {
        DIAG_DEBUG(660212, "An ATSC 3.0 frame cannot be built: the preamble could not be generated (%d of %d leftover cells fitted), so no frame is produced.", got, prefix);
        return {};
    }
    auto body = modulateSubframe(sp, active);
    pre.insert(pre.end(), body.begin(), body.end());
    if (l1Out) *l1Out = l1;
    return pre;
}

std::vector<cf32> buildFrame(const FrameSetup& fs, const std::vector<FramePlp>& plps, L1Basic* l1Out, int* freeOut, FrameTxState* st, const std::vector<FramePlp>* nextPlps) {
    FrameTxState own;
    if (!st) st = &own;
    if (fs.l1ApMode < 1 || fs.l1ApMode > 2) return buildFrameImpl(fs, plps, l1Out, freeOut, st, nullptr, nullptr, false);
    // Additional parity (A/322 6.5.3.2): this frame carries parity bits of the next frame's L1-Detail, so that L1-Detail is known first: the next
    // frame is built as far as its L1-Detail on a copy of the state as this frame leaves it.
    FrameTxState after = *st;
    std::vector<uint8_t> bitsThis, bitsNext;
    if (buildFrameImpl(fs, plps, nullptr, nullptr, &after, nullptr, &bitsThis, true).empty()) return {};
    if (nextPlps) {
        FrameTxState next = after;
        if (buildFrameImpl(fs, *nextPlps, nullptr, nullptr, &next, nullptr, &bitsNext, true).empty()) return {};
    } else bitsNext = bitsThis;
    if (bitsNext.size() != bitsThis.size()) {
        DIAG_DEBUG(582240, "An ATSC 3.0 frame cannot be built: the next frame's L1-Detail has %zu bits but this frame's has %zu, so the additional parity cannot be made and no frame is produced.", bitsNext.size(), bitsThis.size());
        return {};
    }
    std::vector<cf32> ap;
    encodeL1Detail(bitsNext, fs.l1DetailMode, fs.l1ApMode, &ap);
    return buildFrameImpl(fs, plps, l1Out, freeOut, st, &ap, nullptr, false);
}

size_t frameLengthSamples(const Bootstrap& bs, const L1Basic& l1, const L1Detail& d) {
    PreambleParams pp;
    if (!preambleParams(bs.preambleStructure, pp)) return 0;
    size_t total = (size_t)(pp.fftSize + pp.guard) * (l1.preambleNumSymbols + 1);
    for (size_t i = 0; i < d.subframes.size() && (int)i <= l1.numSubframes; i++) {
        int fft, guard, syms;
        if (i == 0) { fft = fftFromCode(l1.firstSubFftSize); guard = guardFromCode(l1.firstSubGuardInterval); syms = l1.firstSubNumOfdmSymbols + 1; }
        else { fft = fftFromCode(d.subframes[i].fftSize); guard = guardFromCode(d.subframes[i].guardInterval); syms = d.subframes[i].numOfdmSymbols + 1; }
        if (!fft || !guard) return 0;
        total += (size_t)(fft + guard) * syms;
    }
    return total;
}

// The parameters of subframe i of the frame (the first one comes from L1-Basic, the others from L1-Detail).
static bool subframeParams(const L1Basic& l1, const L1Detail& d, int i, SubframeParams& s) {
    if (i == 0) { s = subframeFrom(l1, d); return s.fftSize != 0 && s.guard != 0; }
    if (i >= (int)d.subframes.size()) return false;
    const L1DetailSubframe& q = d.subframes[(size_t)i];
    s = SubframeParams();
    s.fftSize = fftFromCode(q.fftSize);
    s.cred = q.reducedCarriers;
    s.guard = guardFromCode(q.guardInterval);
    s.spPattern = q.scatteredPilotPattern;
    s.spBoost = q.scatteredPilotBoost;
    s.numSymbols = q.numOfdmSymbols + 1;
    s.sbsFirst = q.sbsFirst;
    s.sbsLast = q.sbsLast;
    s.freqInterleaver = q.frequencyInterleaver;
    s.sbsNullCells = q.sbsNullCells;
    s.fiOffset = 0;   // the interleaver counts the symbols from the start of each later subframe (A/322 7.3)
    return s.fftSize != 0 && s.guard != 0;
}

void decodeFecBlocks(const Bicm& bicm, const std::vector<std::vector<cf32>>& blocks, float noise, const std::vector<std::vector<float>>* weights,
                     int probe, int threads, PlpResult& pr) {
    const size_t n = blocks.size();
    const bool haveW = weights && weights->size() == n;
    std::vector<std::vector<uint8_t>> bits(n);
    std::vector<char> ok(n, 0);
    // the blocks are independent: they go to the decoder in batches (one block per vector lane), the batches on a few threads
    auto decode = [&](const std::vector<size_t>& idx) {
        // 16 blocks to a batch. Where a batch is decoded word by word (no AVX2: the int16 kernel of atsc3_ldpc_q16.c takes a batch in one
        // go, a word to a lane, so there full batches are the cheapest), fewer when 16 would leave threads idle: a PLP with 34 blocks in a
        // frame made three batches (16, 16, 2), so two threads did all the work whatever the machine had.
        static const bool lanes = dect2_ldpc_q16_available() && !getenv("DECT2_ATSC3_NOQ16");
        const size_t nth = (size_t)std::max(1, threads);
        const size_t bs = lanes ? 16 : std::max<size_t>(1, std::min<size_t>(16, (idx.size() + nth - 1) / nth)), nBatches = (idx.size() + bs - 1) / bs;
        auto work = [&](std::atomic<size_t>& next) {
            for (size_t k; (k = next++) < nBatches;) {
                const size_t from = k * bs, to = std::min(idx.size(), from + bs);
                std::vector<const cf32*> in;
                std::vector<const float*> win;
                for (size_t i = from; i < to; i++) { in.push_back(blocks[idx[i]].data()); if (haveW) win.push_back((*weights)[idx[i]].data()); }
                std::vector<std::vector<uint8_t>> pl;
                std::vector<char> good;
                bicm.decodeBatch(in, noise, pl, good, haveW ? &win : nullptr);
                for (size_t i = from; i < to; i++) { ok[idx[i]] = good[i - from]; bits[idx[i]].swap(pl[i - from]); }
            }
        };
        std::atomic<size_t> next{0};
        const size_t nt = std::min<size_t>(nBatches, (size_t)std::max(1, threads));
        std::vector<std::thread> th;
        for (size_t t = 1; t < nt; t++) th.emplace_back(dect2::namedThread("onair-a3w", work, std::ref(next)));
        work(next);
        for (auto& t : th) t.join();
    };
    bool full = true;
    if (probe > 0 && n > (size_t)probe) {
        // a PLP that has decoded nothing for a while: a few blocks spread over the frame first. A word that cannot decode costs the decoder all its
        // iterations, so a PLP far below its threshold (or one the antenna does not reach) would cost the receiver the time of every one of its
        // blocks in every frame. If one of them decodes, the PLP is decoded in full, in the same batches as without the plan (the probe blocks a
        // second time), so that the result is the same as without it.
        std::vector<size_t> idx;
        for (size_t i = 0; i < (size_t)probe; i++) idx.push_back((2 * i + 1) * n / (2 * (size_t)probe));
        decode(idx);
        full = false;
        for (size_t i : idx) full = full || ok[i];
        if (!full) pr.skipped += (int)(n - idx.size());
    }
    if (full) {
        std::vector<size_t> all(n);
        std::iota(all.begin(), all.end(), (size_t)0);
        decode(all);
    }
    for (size_t k = 0; k < n; k++) {
        pr.blocks++;
        pr.ok.push_back(ok[k] != 0);
        if (ok[k]) {
            bbScramble(bits[k]);
            pr.packets.push_back(bitsToBytes(bits[k]));
            pr.blocksOk++;
        }
    }
}

FrameResult decodeFrame(const cf32* x, size_t n, const Bootstrap& bs, const DecodePlan* plan, const L1ApInput* prevAp) {
    FrameResult r;
    if (plan) r.plan = *plan;
    { DECT2_STAGE("a3.preamble"); r.preamble = decodePreamble(x, n, bs, prevAp); }
    DECT2_STAGE("a3.cells");
    if (!r.preamble.basicOk || !r.preamble.detailOk || r.preamble.detail.subframes.empty()) {
        DIAG_DEBUG_EVERY(401568, 5.0, "The preamble of an ATSC 3.0 frame could not be read (L1-Basic %s, L1-Detail %s), so the frame is not decoded.", r.preamble.basicOk ? "ok" : "failed", r.preamble.detailOk ? "ok" : "failed");
        return r;
    }
    const L1Basic& l1 = r.preamble.basic;
    const L1Detail& d = r.preamble.detail;
    size_t pos = r.preamble.samples;   // the first sample of the subframe being read
    const int nSub = std::min<int>(l1.numSubframes + 1, (int)d.subframes.size());
    for (int si = 0; si < nSub; si++) {
        SubframeParams s;
        if (!subframeParams(l1, d, si, s)) {
            DIAG_DEBUG_EVERY(889278, 5.0, "Subframe %d of an ATSC 3.0 frame has no valid FFT size or guard interval in its L1 signalling, so the rest of the frame is not decoded.", si);
            return r;
        }
        if (si == 0) r.subframe = s;
        const size_t symLen = (size_t)s.fftSize + s.guard;
        if (n < pos + symLen * s.numSymbols) {
            DIAG_DEBUG_EVERY(220786, 5.0, "Subframe %d of an ATSC 3.0 frame is cut off (%zu samples present, %zu needed), so %s.", si, n - std::min(n, pos), symLen * (size_t)s.numSymbols, si == 0 ? "the frame is not decoded" : "only the earlier subframes are decoded");
            if (si == 0) return r;
            break;
        }   // a later subframe that is cut off: what was read before it is still good
        std::vector<cf32> active;
        std::vector<float> nv, wv;
        // 4.0 (docs/SENSITIVITY-4.0-X3.md): the channel state of each cell goes to the soft bits (DECT2_ATSC3_NOCSI=1: one noise for every cell, as 3.9)
        const char* noCsiEnv = getenv("DECT2_ATSC3_NOCSI");
        const bool csi = !(noCsiEnv && *noCsiEnv && *noCsiEnv != '0');
        float snrNoise = 0;
        if (!demodulateSubframe(s, x + pos, n - pos, active, &nv, csi ? &wv : nullptr, &snrNoise)) {
            DIAG_DEBUG_EVERY(612319, 5.0, "Subframe %d of an ATSC 3.0 frame could not be demodulated, so the rest of the frame is not decoded.", si);
            return r;
        }
        pos += symLen * s.numSymbols;
        if (si == 0) r.noiseVar = snrNoise;
        // the data cells of the first subframe start in the last Preamble symbol
        std::vector<cf32> all;
        std::vector<float> noise, weight;
        if (si == 0) { all = r.preamble.leftover; noise.assign(all.size(), r.preamble.leftoverNoise); weight.assign(all.size(), 1.f); }
        all.insert(all.end(), active.begin(), active.end());
        noise.insert(noise.end(), nv.begin(), nv.end());
        if (csi && wv.size() == active.size()) weight.insert(weight.end(), wv.begin(), wv.end()); else weight.clear();
        const bool haveW = !weight.empty() && weight.size() == all.size();
        for (auto& pl : d.subframes[(size_t)si].plps) {
            PlpResult pr;
            pr.id = pl.id;
            FramePlp fp; fp.id = pl.id; fp.fecType = pl.fecType; fp.mod = pl.mod; fp.cod = pl.cod;
            pr.cfg = fp;
            if (r.plan.isLeftOut(pl.id)) {   // not wanted by the receiver: no cells, no FEC decoding
                pr.leftOut = true;
                r.plps.push_back(std::move(pr));
                continue;
            }
            BicmConfig bc = plpBicm(fp);
            Bicm bicm(bc);
            PlpAlloc a;
            a.start = pl.start; a.size = pl.size; a.dispersed = pl.type == 1; a.numSubslices = pl.numSubslices; a.subsliceInterval = pl.subsliceInterval;
            const LdmCore ldm = ldmCoreOf(d.subframes[(size_t)si], pl);   // the Core layer of an LDM pair: the Enhanced layer is noise
            auto planeCells = [&](int first, int count, std::vector<cf32>& cells, double& nsum, std::vector<float>* wout = nullptr) {
                cells.resize((size_t)count);
                if (wout) wout->assign((size_t)count, 1.f);
                nsum = 0;
                for (int i = 0; i < count; i++) {
                    long idx = plpCellIndex(a, first + i);
                    cells[(size_t)i] = idx >= 0 && idx < (long)all.size() ? all[(size_t)idx] : cf32(0, 0);
                    double n = idx >= 0 && idx < (long)noise.size() ? noise[(size_t)idx] : 0;
                    if (wout) (*wout)[(size_t)i] = idx >= 0 && idx < (long)weight.size() ? weight[(size_t)idx] : 0.f;
                    ldmCoreCell(ldm, cells[(size_t)i], n, wout ? &(*wout)[(size_t)i] : nullptr);
                    nsum += n;
                }
            };
            if (bicm.ok() && pl.tiMode == 1 && pl.layer == 0 && a.size > 0) {
                pr.cti = true;
                pr.ctiRows = ctiRows(pl.ctiDepth, pl.tiExtendedInterleaving != 0);
                pr.ctiStartRow = pl.ctiStartRow; pr.ctiFecBlockStart = pl.ctiFecBlockStart;
                double nsum;
                planeCells(0, a.size, pr.cells, nsum, haveW ? &pr.cellW : nullptr);   // the weights go through the receiver's de-interleaver too
                pr.noise = (float)std::max(nsum / a.size, 0.002);
            } else if (bicm.ok() && pl.tiMode == 0 && pl.layer == 0 && a.size > 0) {
                const int cb = bicm.cells();
                const int first = std::min(std::max(pl.fecBlockStart, 0), a.size);   // the first complete FEC block starts here
                const int whole = (a.size - first) / cb;
                std::vector<std::vector<cf32>> blocks;
                std::vector<std::vector<float>> wblocks;
                double nsum = 0;
                for (int b = 0; b < whole; b++) {
                    blocks.emplace_back();
                    wblocks.emplace_back();
                    double ns;
                    planeCells(first + b * cb, cb, blocks.back(), ns, haveW ? &wblocks.back() : nullptr);
                    nsum += ns;
                }
                const float nz = (float)std::max(nsum / std::max<double>(1.0, (double)blocks.size() * cb), 0.002);
                if (!blocks.empty()) decodeFecBlocks(bicm, blocks, nz, haveW ? &wblocks : nullptr, r.plan.probeBlocks(pl.id), 1, pr);
                if (first > 0 || first + whole * cb < a.size) {   // blocks across the frame boundaries
                    pr.straddle = true;
                    pr.noise = nz;
                    double ns;
                    planeCells(0, first, pr.head, ns, haveW ? &pr.headW : nullptr);
                    planeCells(first + whole * cb, a.size - first - whole * cb, pr.tail, ns, haveW ? &pr.tailW : nullptr);
                }
            } else if (bicm.ok() && pl.tiMode == 2 && pl.layer == 0 && pl.htiInterSubframe == 1 && pl.htiNumTiBlocks > 0 && a.size > 0 &&
                       (int)pl.htiNumFecBlocks.size() >= pl.htiNumTiBlocks + 1) {
                // hybrid time interleaver across subframes: the receiver keeps this subframe's cells until the interleaving frame is complete
                pr.htiInter = true;
                pr.hti = pl;
                double nsum;
                planeCells(0, a.size, pr.cells, nsum, haveW ? &pr.cellW : nullptr);
                pr.noise = (float)std::max(nsum / a.size, 0.002);
            } else if (bicm.ok() && pl.tiMode == 2 && pl.layer == 0 && (pl.htiInterSubframe == 0 || pl.htiNumTiBlocks == 0) && a.size > 0 && !pl.htiNumFecBlocks.empty()) {
                // hybrid time interleaver inside the subframe: the interleaving frame is a few TI blocks, each deinterleaved on its own
                // (inter-subframe interleaving over one subframe is the same, with the one TI block of the interleaving frame)
                const int cb = bicm.cells();
                const int nTi = pl.htiInterSubframe == 1 ? 1 : pl.htiNumTiBlocks + 1, nFecIf = pl.htiNumFecBlocks[0] + 1;
                const int nFecMax = (pl.htiNumFecBlocksMax + 1 + nTi - 1) / nTi;   // per TI block: the columns of the twisted block interleaver
                if ((long)nFecIf * cb <= a.size) {
                    std::vector<std::vector<cf32>> blocks;
                    std::vector<std::vector<float>> wblocks;
                    double nsum = 0;
                    int first = 0;
                    for (int t = 0; t < nTi; t++) {
                        const int nFec = htiBlocksInTiBlock(nFecIf, nTi, t);
                        std::vector<cf32> ti;
                        std::vector<float> tw;
                        double ns;
                        planeCells(first, nFec * cb, ti, ns, haveW ? &tw : nullptr);
                        nsum += ns;
                        first += nFec * cb;
                        std::vector<cf32> de = htiDeinterleave(ti, cb, nFec, nFecMax, pl.htiCellInterleaver != 0);
                        std::vector<cf32> dw;
                        if (haveW) {   // the weights through the same de-interleaver (as the real parts of a cell vector)
                            std::vector<cf32> twc(tw.size());
                            for (size_t i = 0; i < tw.size(); i++) twc[i] = cf32(tw[i], 0.f);
                            dw = htiDeinterleave(twc, cb, nFec, nFecMax, pl.htiCellInterleaver != 0);
                        }
                        for (int f = 0; f < nFec && (size_t)(f + 1) * cb <= de.size(); f++) {
                            blocks.emplace_back(de.begin() + (size_t)f * cb, de.begin() + (size_t)(f + 1) * cb);
                            if (haveW && dw.size() == de.size()) { wblocks.emplace_back((size_t)cb); for (int i = 0; i < cb; i++) wblocks.back()[(size_t)i] = dw[(size_t)f * cb + i].real(); }
                        }
                    }
                    if (!blocks.empty()) decodeFecBlocks(bicm, blocks, (float)std::max(nsum / ((double)nFecIf * cb), 0.002), haveW && wblocks.size() == blocks.size() ? &wblocks : nullptr, r.plan.probeBlocks(pl.id), 1, pr);
                }
            }
            r.plps.push_back(std::move(pr));
        }
    }
    r.ok = true;
    return r;
}

} // namespace atsc3
} // namespace dect2
