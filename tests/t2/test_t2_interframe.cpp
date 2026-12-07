// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T2 PLPs with TIME_IL_TYPE = 1 (EN 302 755 cl. 6.5.1): one interleaving frame (one TI block) spread over P_I T2 frames, with FRAME_INTERVAL (I_JUMP) 1 or 2.
// Every decoded FEC block must equal the baseband frame that was sent, noiseless and with noise. A second PLP in the same signal is a plain one (TIME_IL_TYPE 0).
// Simulated signals.
#include "dect2/t2/t2gen.h"
#include "dect2/t2/t2rx.h"
#include "dect2/common/stable_random.h"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <atomic>
#include <map>
#include <set>
#include "dect2/t2/t2profile.h"
#include <mutex>
#include <random>
#include <thread>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)
struct Cfg { const char* name; int pI; int iJump; int wantPlp; double snr; int groups; int drop = -1; int blocks = 2; int mod = 2; bool overLimit = false; int start = 0; };   // snr <= 0: noiseless; drop: index of a T2 frame never fed; start: the first T2 frame fed (the frames before it are only generated, so FRAME_IDX is near the wrap when the receiver locks)
static void run(const Cfg& c) {
    uint64_t nA = 0, nB = 0;
    auto srcA = [&nA](uint8_t* p) { memset(p, 0, 188); p[0] = 0x47; p[1] = 0x02; p[2] = 0x00; p[3] = 0x10 | (nA & 15); for (int k = 4; k < 188; k++) p[k] = (uint8_t)(nA * 7 + k); nA++; };
    auto srcB = [&nB](uint8_t* p) { memset(p, 0, 188); p[0] = 0x47; p[1] = 0x03; p[2] = 0x00; p[3] = 0x10 | (nB & 15); for (int k = 4; k < 188; k++) p[k] = (uint8_t)(nB * 5 + k); nB++; };
    TxParams tp; tp.s1 = 0; tp.s2field1 = 1; tp.giIdx = 2; tp.pp = 0; tp.payload = true; tp.plpRot = false; tp.subSlices = 1;
    TxPlp a; a.id = 1; a.type = 1; a.group = 1; a.mod = c.mod; a.cod = 2; a.blocks = c.blocks; a.ti = c.pI; a.tiType = 1; a.iJump = c.iJump; a.tsSource = srcA;
    TxPlp b; b.id = 2; b.type = 1; b.group = 1; b.mod = 1; b.cod = 2; b.blocks = 2; b.ti = 1; b.tsSource = srcB;
    tp.plps = {a, b};
    T2Generator gen(tp);
    const int nt2 = gen.l1pre().numFrames;
    const double bw = 8, fn = nativeRateHz(bw);
    T2Receiver rx; rx.configure(fn, bw); rx.selectPlp(c.wantPlp); rx.setBlocking(true);
    std::atomic<int> cur{0};
    std::mutex mu; std::vector<PlpResult> res; std::vector<int> resCur;
    rx.setPlpCallback([&](const PlpResult& r) { std::lock_guard<std::mutex> k(mu); res.push_back(r); resCur.push_back(cur.load()); });
    std::map<int, std::map<int, std::vector<std::vector<uint8_t>>>> sent;   // plp -> frame (absolute index) the data comes out at -> baseband frames
    std::mt19937 rng(3); dect2::normal_distribution<float> nd(0.f, 1.f);
    const auto began = std::chrono::steady_clock::now();
    std::vector<cf32> f;
    size_t groupBase = 0;
    const int span = c.pI * c.iJump, frames = c.groups * span;
    for (int i = 0; i < frames + 1; i++) {   // one more frame: a frame's data comes out when the next one has been fed
        cur = i;
        gen.nextFrame(f);
        if (i % span == 0) sent[1][i + (c.pI - 1) * c.iJump] = gen.lastBbFrames(1);   // an interleaving frame is complete at its last piece
        sent[2][i] = gen.lastBbFrames(2);
        if (i == c.drop || i < c.start) continue;   // this whole T2 frame is lost
        if (c.snr > 0) {
            double pw = 0; for (auto& v : f) pw += std::norm(v); pw /= f.size();
            const float sg = (float)std::sqrt(pw / std::pow(10.0, c.snr / 10) / 2);
            for (auto& v : f) v += cf32{nd(rng), nd(rng)} * sg;
        }
        auto wanted = [&] { std::lock_guard<std::mutex> k(mu); return res.size(); };
        const size_t before = wanted();
        const int endMod = ((c.pI - 1) * c.iJump) % span;
        if (i % span == endMod) groupBase = before;   // results before the last piece of an interleaving frame is fed
        for (size_t o = 0; o < f.size(); o += 1 << 16) rx.feed(f.data() + o, std::min<size_t>(1 << 16, f.size() - o));
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        // wait for the decoder so it keeps in step: the interleaving frame comes out by the time the frame after its last piece is fed
        if (c.wantPlp == 2) { for (int w = 0; before > 0 && w < 300 && wanted() <= before; w++) std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
        else if (i % span == (endMod + 1) % span && i > endMod) { for (int w = 0; w < 200 && wanted() <= groupBase; w++) std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    }
    RxTelemetry t; uint64_t q = 0; size_t seen = 0;
    for (int i = 0, still = 0; i < 1500 && still < 100; i++) { rx.telemetry(t, q); std::this_thread::sleep_for(std::chrono::milliseconds(10)); size_t n; { std::lock_guard<std::mutex> k(mu); n = res.size(); } still = n == seen ? still + 1 : 0; seen = n; }
    int got = 0, same = 0, bad = 0;
    std::set<int> exact;   // absolute frames whose blocks all came out exactly as sent
    for (size_t ri = 0; ri < res.size(); ri++) {
        const PlpResult& r = res[ri];
        if (r.plpId != c.wantPlp) continue;
        const int cu = resCur[ri];
        const int abs = cu - (((cu - r.t2Frame) % nt2) + nt2) % nt2;   // FRAME_IDX wraps at NUM_T2_FRAMES
        auto& m = sent[r.plpId]; auto it = abs < 0 ? m.end() : m.find(abs);
        if (it == m.end()) { if (c.wantPlp == 1) bad++; continue; }   // a result no interleaving frame ended at: wrong data
        got++;
        bool all = r.frames.size() == it->second.size();
        for (size_t k = 0; k < r.frames.size() && k < it->second.size(); k++) { if (r.frames[k].bits.empty()) { all = false; continue; } if (r.frames[k].bits == it->second[k]) same++; else { bad++; all = false; } }
        if (all) exact.insert(abs);
    }
    int listed = 0; for (auto& p : t.plpList) if (p.id == 1) listed = p.supported ? 1 : -1;
    printf("%-28s want %d: %d results %d same %d bad, %zu exact, unsupported %zu (%.1f s)\n", c.name, c.wantPlp, got, same, bad, exact.size(), t.unsupported.size(), std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count());
    if (c.overLimit) {
        CHECK(got == 0 && bad == 0, "%s: an over-limit PLP produced %d results (%d bad)", c.name, got, bad);
        CHECK(listed == -1, "%s: PLP list does not flag the PLP that exceeds M_TI", c.name);
        bool named = false; for (auto& u : t.unsupported) if (u.find("M_TI") != std::string::npos) named = true;
        CHECK(named, "%s: no M_TI reason listed", c.name);
        return;
    }
    if (c.wantPlp == 1) {
        // lock-in is the first interleaving frame (at most the second group); every later one must decode exactly, except the one that lost a T2 frame
        std::vector<int> ends;
        for (int g = 0; g < c.groups; g++) {
            const int start = g * span, end = start + (c.pI - 1) * c.iJump;
            bool lost = c.drop >= start && c.drop <= end && (c.drop - start) % c.iJump == 0;
            if (!lost && start >= c.start) ends.push_back(end);
        }
        const int first = exact.empty() ? -1 : *exact.begin();
        CHECK(first >= 0 && first <= c.start + (c.start ? 4 : 2) * span, "%s: no exact interleaving frame by the lock-in group (first %d)", c.name, first);
        int missing = 0, after = 0;
        for (int e : ends) if (first >= 0 && e >= first) { after++; if (!exact.count(e)) { missing++; printf("  missing frame %d\n", e); } }
        CHECK(missing == 0 && after >= c.groups - c.start / span - 3, "%s: %d of %d interleaving frames after lock-in did not decode exactly", c.name, missing, after);
        CHECK(bad == 0, "%s: %d wrong blocks", c.name, bad);
        if (c.drop >= 0) CHECK(!ends.empty() && exact.count(ends.back()), "%s: no recovery after the lost frame", c.name);
    } else {
        const int minGot = c.groups * span / 2;
        CHECK(got >= minGot && same >= 2 * minGot && bad == 0, "%s: PLP %d got %d same %d bad %d (need %d results)", c.name, c.wantPlp, got, same, bad, minGot);
    }
    CHECK(listed == 1, "%s: PLP list still flags the inter-frame PLP as not decoded", c.name);
    for (auto& u : t.unsupported) CHECK(u.find("interleaving") == std::string::npos, "still flagged: %s", u.c_str());
}
int main() {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    run({"P_I 2, I_JUMP 1", 2, 1, 1, 0, 4});
    run({"P_I 2, I_JUMP 1, noise", 2, 1, 1, 30, 4});
    run({"P_I 4, I_JUMP 1", 4, 1, 1, 0, 3});
    run({"P_I 4, I_JUMP 1, noise", 4, 1, 1, 30, 3});
    run({"P_I 2, I_JUMP 2", 2, 2, 1, 0, 3});
    run({"P_I 2, I_JUMP 2, noise", 2, 2, 1, 30, 3});
    run({"P_I 4, I_JUMP 2", 4, 2, 1, 0, 3});
    run({"P_I 4, I_JUMP 2, noise", 4, 2, 1, 30, 3});
    run({"plain PLP beside, I_JUMP 2", 2, 2, 2, 30, 3});
    // frame loss: one whole T2 frame never arrives; only its interleaving frame is lost
    run({"loss, P_I 4, I_JUMP 1", 4, 1, 1, 0, 6, 9});
    run({"loss, P_I 2, I_JUMP 2", 2, 2, 1, 0, 6, 12});
    // FRAME_IDX wraps at NUM_T2_FRAMES (240): decoding goes on across it (P_I 4 x I_JUMP 1 divides 240)
    run({"wrap of FRAME_IDX, P_I 4", 4, 1, 1, 0, 62, -1, 2, 2, false, 208});
    // M_TI: 20 QPSK blocks of 32400 cells are one TI block of 648000 cells, more than 2^19 + 2^15
    run({"over M_TI", 4, 1, 1, 0, 2, -1, 20, 0, true});
    {
        // t2LiteMaxBlocks counts P_I and I_JUMP: the 4 Mbit/s are spread over more frames
        const int one = t2LiteMaxBlocks(7032, 8100, 0.1, 0), four = t2LiteMaxBlocks(7032, 8100, 0.1, 0, 4, 2);
        CHECK(one > 0 && four >= 8 * one - 7 && four <= 8 * one + 7, "t2LiteMaxBlocks P_I 4 I_JUMP 2: %d vs %d", four, one);
        CHECK(t2LiteMaxBlocks(7032, 8100, 10.0, 1, 4, 1) == (int)(kT2TiCellsLite / 8100), "t2LiteMaxBlocks inter-frame TI memory limit");
        CHECK(t2TiMemoryFits(kT2TiCellsBase, false) && !t2TiMemoryFits(kT2TiCellsBase + 1, false) && !t2TiMemoryFits(kT2TiCellsLite + 1, true), "t2TiMemoryFits limits");
    }
    printf(fails ? "t2 interframe FAILED\n" : "t2 interframe passed\n");
    return fails ? 1 : 0;
}
