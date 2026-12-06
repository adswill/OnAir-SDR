// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATSC 3.0 hybrid time interleaver with inter-subframe interleaving (A/322 7.1.5.5 to 7.1.5.7, L1D_plp_HTI_inter_subframe = 1): the
// convolutional delay line on its own (every FEC block comes back, the cells of one interleaving frame are spread over several subframes), and
// whole frames through the transmitter and the receiver, clean and in noise with an echo, with and without the cell interleaver, with and without
// the additional parity of L1-Detail, decoded to exactly the baseband packets that were sent.
#include "dect2/atsc3/atsc3_frame.h"
#include "dect2/atsc3/atsc3_bb.h"
#include "dect2/atsc3/atsc3_receiver.h"
#include "dect2/atsc3/atsc3_ti.h"
#include "dect2/common/stable_random.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <set>

using namespace dect2;
using namespace dect2::atsc3;

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

// ---- the delay line alone
static void delayLine() {
    std::mt19937 rng(7);
    struct Case { int nr, niu, nMax; bool ci; std::vector<int> counts; } cases[] = {
        {240, 1, 3, false, {2, 3, 1, 3}},
        {1500, 2, 2, true, {1, 2, 2, 1, 1, 2, 2}},
        {1501, 3, 3, true, {2, 1, 3, 2, 3, 1, 1, 2, 3, 2}},      // the rows are not a multiple of the number of units (the cell interleaver is defined for 1025 to 16384+ cells)
        {250, 4, 2, false, {1, 2, 2, 1, 2, 1, 2, 2, 1, 1, 2}},
        {1999, 7, 3, true, {3, 1, 2, 2, 3, 1, 2, 3, 3, 1, 2, 2, 1, 3, 2}},
        {60, 16, 2, false, {2, 1, 1, 2, 2, 1, 2, 1, 1, 2, 2, 2, 1, 1, 2, 1, 2, 2, 1, 1, 2, 2, 1, 2, 1, 1, 2, 2, 1, 2, 1, 1, 2}},
    };
    const int eta = 6;
    std::vector<cf32> cons(1 << eta);
    for (int i = 0; i < (int)cons.size(); i++) cons[i] = cf32(0.01f * (float)(i % 8) + 0.1f, 0.01f * (float)(i / 8) - 0.2f);   // the initial cells are among these
    for (auto& cs : cases) {
        char m[160];
        HtiInterTx tx(cs.nr, cs.niu, cs.nMax, cs.ci, eta, cons);
        HtiInterRx rx(cs.nr, cs.niu, cs.nMax, cs.ci);
        const int F = (int)cs.counts.size();
        std::vector<std::vector<cf32>> sent((size_t)F);   // the FEC blocks of each interleaving frame, back to back; the cell value tells where it came from
        std::vector<std::vector<std::vector<cf32>>> sub((size_t)F);
        bool ok = true, outOk = true;
        std::vector<std::set<int>> framesOfSubframe((size_t)F);   // which interleaving frames each subframe carries cells of
        for (int s = 0; s < F; s++) {
            const int nFec = cs.counts[(size_t)s];
            for (int b = 0; b < nFec; b++)
                for (int q = 0; q < cs.nr; q++) sent[(size_t)s].push_back(cf32((float)(s * 100 + b + 1), (float)q));
            auto out = tx.push(sent[(size_t)s], nFec);
            const auto list = tx.numFecList();
            // the subframe's size: row p from the interleaving frame that began p mod niu subframes before (one cell before the start)
            size_t want = 0;
            for (int p = 0; p < cs.nr; p++) want += (size_t)list[(size_t)(p % cs.niu)];
            ok = ok && out.size() == want;
            for (const cf32& c : out) { if (c.real() >= 1.f && c.imag() >= 0.f && c.imag() < (float)cs.nr) framesOfSubframe[(size_t)s].insert((int)(c.real() / 100.f)); }
            std::vector<std::vector<cf32>> blocks;
            std::vector<std::vector<float>> wb;
            std::vector<float> w(out.size(), 1.f);
            const bool pushed = rx.push(out, &w, list, blocks, &wb);
            ok = ok && pushed;
            if (s < cs.niu - 1) outOk = outOk && blocks.empty();
            else {
                const int n = s - cs.niu + 1;   // the interleaving frame this subframe completes
                outOk = outOk && (int)blocks.size() == cs.counts[(size_t)n] && wb.size() == blocks.size();
                for (int b = 0; b < (int)blocks.size() && outOk; b++)
                    for (int q = 0; q < cs.nr; q++) if (blocks[(size_t)b][(size_t)q] != sent[(size_t)n][(size_t)b * cs.nr + q]) { outOk = false; break; }
            }
        }
        snprintf(m, sizeof m, "delay line (rows %d, units %d): subframe sizes follow L1D_plp_HTI_num_fec_blocks", cs.nr, cs.niu);
        CHECK(ok, m);
        snprintf(m, sizeof m, "delay line (rows %d, units %d): every interleaving frame comes back, FEC block by FEC block", cs.nr, cs.niu);
        CHECK(outOk, m);
        // the spread: a subframe carries cells of as many interleaving frames as there are units (once the line is full)
        if (cs.niu > 1 && F > cs.niu) {
            const size_t got = framesOfSubframe[(size_t)(F - 1)].size();
            snprintf(m, sizeof m, "delay line (rows %d, units %d): a subframe carries cells of %d interleaving frames (%zu)", cs.nr, cs.niu, std::min(cs.niu, cs.nr), got);
            CHECK((int)got == std::min(cs.niu, cs.nr), m);
        }
        // the cells of the first interleaving frame are in as many subframes
        if (cs.niu > 1) {
            int in = 0;
            for (int s = 0; s < F; s++) in += framesOfSubframe[(size_t)s].count(0) ? 1 : 0;
            snprintf(m, sizeof m, "delay line (rows %d, units %d): the first interleaving frame is spread over %d subframes (%d)", cs.nr, cs.niu, std::min(cs.niu, cs.nr), in);
            CHECK(in == std::min(cs.niu, cs.nr), m);
        }
        // before the start the delay line holds constellation points: the first subframe has no cell of an earlier frame that is not one
        if (cs.niu > 1) {
            HtiInterTx t2(cs.nr, cs.niu, cs.nMax, cs.ci, eta, cons);
            auto out = t2.push(sent[0], cs.counts[0]);
            int fromCons = 0, fromData = 0;
            for (const cf32& c : out) {
                bool isCons = false;
                for (const cf32& k : cons) if (k == c) { isCons = true; break; }
                if (isCons) fromCons++; else fromData++;
            }
            const int visitsRow0 = (cs.nr + cs.niu - 1) / cs.niu;   // rows 0, niu, 2 niu ... come from the interleaving frame that began now
            snprintf(m, sizeof m, "delay line (rows %d, units %d): the first subframe holds the initial state and %d data cells", cs.nr, cs.niu, visitsRow0 * cs.counts[0]);
            CHECK(fromData == visitsRow0 * cs.counts[0] && fromCons == (int)out.size() - fromData, m);
        }
    }
}

// ---- whole frames
struct Run { int niu, nFecMax; bool ci; std::vector<int> counts; double snr; int apMode; const char* name; };

static void frames(const Run& r, std::mt19937& rng, dect2::normal_distribution<float>& g) {
    char m[200];
    const int F = (int)r.counts.size();
    FrameSetup fs;
    fs.bs.preambleStructure = 0; fs.bs.bsrCoefficient = 8; fs.bs.numSymbols = 4;
    fs.fftCode = 0; fs.guardCode = 1; fs.spPattern = 4; fs.numSymbols = 30; fs.preambleSymbols = 1; fs.l1DetailMode = 3; fs.l1ApMode = r.apMode;
    auto plpFor = [&](int count, std::vector<std::vector<uint8_t>>* sentOut) {
        FramePlp p;
        p.id = 1; p.fecType = 2; p.mod = 0; p.cod = 3;   // CRC + 16K LDPC, QPSK, 5/15: 8100 cells per FEC block
        p.tiMode = 2; p.htiNiu = r.niu; p.htiNumFecBlocksMax = r.nFecMax; p.htiCellInterleaver = r.ci;
        Bicm b(plpBicm(p));
        for (int i = 0; i < count; i++) {
            std::vector<uint8_t> alp(b.kPayload() / 8);
            for (auto& v : alp) v = rng() & 255;
            auto pk = makeBbPacket(b.kPayload() / 8, alp, 0, i);
            p.bbPackets.push_back(pk);
            if (sentOut) sentOut->push_back(pk);
        }
        return p;
    };
    // the interleaving frame of every frame: its FEC blocks are the baseband packets sent
    std::vector<std::vector<std::vector<uint8_t>>> sent((size_t)F);
    std::vector<FramePlp> plps;
    for (int f = 0; f < F; f++) plps.push_back(plpFor(r.counts[(size_t)f], &sent[(size_t)f]));
    FrameTxState txs;
    Atsc3Receiver recv;
    HtiInterRx rx(8100, r.niu, r.nFecMax, r.ci);
    Bicm bicm(plpBicm(plps[0]));
    L1ApInput prevAp;
    long expect = 0;
    int built = 0, decoded = 0;
    int packetsOk = 0, packetsAll = 0;
    for (int f = 0; f < F; f++) {
        const std::vector<FramePlp> self{plps[(size_t)f]};
        const std::vector<FramePlp> next{plps[(size_t)std::min(f + 1, F - 1)]};
        L1Basic l1;
        auto tx = buildFrame(fs, self, &l1, nullptr, &txs, &next);
        if (tx.empty()) continue;
        built++;
        CHECK(l1.l1DetailAdditionalParityMode == r.apMode, "L1-Basic carries the additional parity mode");
        std::vector<cf32> y(tx.size() + 300, cf32(0, 0));
        for (size_t i = 0; i < tx.size(); i++) y[i] += tx[i];
        if (r.snr < 100) {
            for (size_t i = 0; i + 25 < tx.size(); i++) y[i + 25] += tx[i] * cf32(0.2f, -0.1f);
            double sig = 0;
            for (size_t i = 0; i < tx.size(); i++) sig += std::norm(y[i]);
            sig /= (double)tx.size();
            const float sigma = (float)std::sqrt(sig / std::pow(10.0, r.snr / 10.0) / 2.0);
            for (auto& v : y) v += cf32{g(rng), g(rng)} * sigma;
        }
        // the decoder on its own: the PLP's cells of this subframe, then the delay line and the FEC
        const L1ApInput before = prevAp;   // the additional parity the frame before carried for this frame's L1-Detail
        auto fr = decodeFrame(y.data(), y.size(), fs.bs, nullptr, before.mode > 0 ? &before : nullptr);
        prevAp = fr.preamble.ap;
        if (r.apMode > 0) CHECK(fr.preamble.ap.mode == r.apMode && (int)fr.preamble.ap.cells.size() == l1DetailApCells(l1.l1DetailSizeBytes, 3, r.apMode), "the frame hands the additional parity on");
        if (!fr.ok || fr.plps.size() != 1) { CHECK(false, "frame decoded"); continue; }
        decoded++;
        const PlpResult& pr = fr.plps[0];
        const int niuNow = r.niu;
        std::vector<std::vector<uint8_t>> pk;
        if (niuNow == 1) {   // one unit: no delay line, the interleaving frame is decoded in the frame
            CHECK(!pr.htiInter && pr.blocks == r.counts[(size_t)f], "one unit: the blocks of the frame decoded");
            pk = pr.packets;
            int n = f;
            packetsAll += (int)sent[(size_t)n].size();
            for (size_t i = 0; i < pk.size() && i < sent[(size_t)n].size(); i++) packetsOk += pk[i] == sent[(size_t)n][i];
            expect += (long)sent[(size_t)n].size();
        } else {
            CHECK(pr.htiInter && pr.cells.size() > 0 && pr.hti.htiInterSubframe == 1 && pr.hti.htiNumTiBlocks == r.niu - 1 && pr.hti.htiCellInterleaver == (r.ci ? 1 : 0), "the PLP is read as inter-subframe HTI");
            std::vector<int> list;
            for (int v : pr.hti.htiNumFecBlocks) list.push_back(v + 1);
            std::vector<std::vector<cf32>> blocks;
            std::vector<std::vector<float>> wb;
            const bool pushed = rx.push(pr.cells, pr.cellW.size() == pr.cells.size() ? &pr.cellW : nullptr, list, blocks, &wb);
            CHECK(pushed, "the subframe's cells fit the numbers of FEC blocks in L1-Detail");
            if (f >= r.niu - 1) {
                const int n = f - r.niu + 1;
                CHECK((int)blocks.size() == r.counts[(size_t)n], "the interleaving frame that was completed has the signalled number of FEC blocks");
                PlpResult o;
                if (!blocks.empty()) decodeFecBlocks(bicm, blocks, pr.noise, wb.size() == blocks.size() ? &wb : nullptr, 0, 1, o);
                packetsAll += (int)sent[(size_t)n].size();
                for (size_t i = 0, j = 0; i < o.ok.size(); i++) { if (!o.ok[i]) continue; if (i < sent[(size_t)n].size()) packetsOk += o.packets[j] == sent[(size_t)n][i]; j++; }
                expect += (long)sent[(size_t)n].size();
            }
        }
        // and through the receiver (its own delay line, frame by frame)
        recv.pushFrame(y.data(), y.size(), fs.bs, before.mode > 0 ? &before : nullptr);
    }
    snprintf(m, sizeof m, "%s: all %d frames built", r.name, F);
    CHECK(built == F, m);
    snprintf(m, sizeof m, "%s: all frames decoded", r.name);
    CHECK(decoded == F, m);
    printf("  %-34s niu %2d, %d frames: %d of %d baseband packets exact\n", r.name, r.niu, F, packetsOk, packetsAll);
    snprintf(m, sizeof m, "%s: every baseband packet sent comes back exactly", r.name);
    CHECK(packetsAll > 0 && packetsOk == packetsAll, m);
    const ReceiverStats st = recv.stats();
    snprintf(m, sizeof m, "%s: the receiver delivers %ld baseband packets (%ld)", r.name, expect, st.bbPackets);
    CHECK(st.bbPackets == expect && st.bbBad == 0, m);
}

int main() {
    delayLine();
    std::mt19937 rng(91);
    dect2::normal_distribution<float> g(0.f, 1.f);
    const Run runs[] = {
        {1, 3, false, {2, 3, 1, 3}, 200, 0, "one unit, clean"},
        {3, 3, true, {2, 1, 3, 2, 3, 1, 2, 2, 1, 3}, 200, 0, "3 units, cell interleaver, clean"},
        {3, 3, true, {2, 1, 3, 2, 3, 1, 2, 2, 1, 3}, 14, 0, "3 units, cell interleaver, noise and echo"},
        {2, 2, false, {1, 2, 2, 1, 1, 2, 2, 1}, 14, 0, "2 units, noise and echo"},
        {7, 2, true, {1, 2, 1, 1, 2, 1, 2, 2, 1, 1, 2, 1}, 200, 0, "7 units (rows not a multiple), clean"},
        {3, 3, true, {2, 1, 3, 2, 3, 1, 2, 2, 1, 3}, 200, 2, "3 units, additional parity 2"},
        {2, 2, false, {1, 2, 2, 1, 1, 2, 2, 1}, 14, 1, "2 units, additional parity 1, noise"},
    };
    for (auto& r : runs) frames(r, rng, g);
    printf(fails ? "atsc3 hti inter: FAILED\n" : "atsc3 hti inter: ok\n");
    return fails ? 1 : 0;
}
