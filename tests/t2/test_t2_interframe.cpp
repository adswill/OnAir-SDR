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
#include <map>
#include <mutex>
#include <random>
#include <thread>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)
struct Cfg { const char* name; int pI; int iJump; int wantPlp; double snr; int groups; };   // snr <= 0: noiseless
static void run(const Cfg& c) {
    uint64_t nA = 0, nB = 0;
    auto srcA = [&nA](uint8_t* p) { memset(p, 0, 188); p[0] = 0x47; p[1] = 0x02; p[2] = 0x00; p[3] = 0x10 | (nA & 15); for (int k = 4; k < 188; k++) p[k] = (uint8_t)(nA * 7 + k); nA++; };
    auto srcB = [&nB](uint8_t* p) { memset(p, 0, 188); p[0] = 0x47; p[1] = 0x03; p[2] = 0x00; p[3] = 0x10 | (nB & 15); for (int k = 4; k < 188; k++) p[k] = (uint8_t)(nB * 5 + k); nB++; };
    TxParams tp; tp.s1 = 0; tp.s2field1 = 1; tp.giIdx = 2; tp.pp = 0; tp.payload = true; tp.plpRot = false; tp.subSlices = 1;
    TxPlp a; a.id = 1; a.type = 1; a.group = 1; a.mod = 2; a.cod = 2; a.blocks = 2; a.ti = c.pI; a.tiType = 1; a.iJump = c.iJump; a.tsSource = srcA;
    TxPlp b; b.id = 2; b.type = 1; b.group = 1; b.mod = 1; b.cod = 2; b.blocks = 2; b.ti = 1; b.tsSource = srcB;
    tp.plps = {a, b};
    T2Generator gen(tp);
    const double bw = 8, fn = nativeRateHz(bw);
    T2Receiver rx; rx.configure(fn, bw); rx.selectPlp(c.wantPlp); rx.setBlocking(true);
    std::mutex mu; std::vector<PlpResult> res;
    rx.setPlpCallback([&](const PlpResult& r) { std::lock_guard<std::mutex> k(mu); res.push_back(r); });
    std::map<int, std::map<int, std::vector<std::vector<uint8_t>>>> sent;   // plp -> frame the data comes out at -> baseband frames
    std::mt19937 rng(3); dect2::normal_distribution<float> nd(0.f, 1.f);
    std::vector<cf32> f;
    const int frames = c.groups * c.pI * c.iJump;
    for (int i = 0; i < frames; i++) {
        gen.nextFrame(f);
        if (i % (c.pI * c.iJump) == 0) sent[1][i + (c.pI - 1) * c.iJump] = gen.lastBbFrames(1);   // an interleaving frame is complete at its last piece
        sent[2][i] = gen.lastBbFrames(2);
        if (c.snr > 0) {
            double pw = 0; for (auto& v : f) pw += std::norm(v); pw /= f.size();
            const float sg = (float)std::sqrt(pw / std::pow(10.0, c.snr / 10) / 2);
            for (auto& v : f) v += cf32{nd(rng), nd(rng)} * sg;
        }
        auto wanted = [&] { std::lock_guard<std::mutex> k(mu); return res.size(); };
        const size_t before = wanted();
        for (size_t o = 0; o < f.size(); o += 1 << 16) rx.feed(f.data() + o, std::min<size_t>(1 << 16, f.size() - o));
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        for (int w = 0; before > 0 && w < 300 && wanted() <= before && (c.wantPlp == 2 || (i % (c.pI * c.iJump)) == (c.pI - 1) * c.iJump); w++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    RxTelemetry t; uint64_t q = 0; size_t seen = 0;
    for (int i = 0, still = 0; i < 1500 && still < 100; i++) { rx.telemetry(t, q); std::this_thread::sleep_for(std::chrono::milliseconds(10)); size_t n; { std::lock_guard<std::mutex> k(mu); n = res.size(); } still = n == seen ? still + 1 : 0; seen = n; }
    int got = 0, same = 0, bad = 0;
    for (auto& r : res) {
        if (r.plpId != c.wantPlp) continue;
        auto& m = sent[r.plpId]; auto it = m.find(r.t2Frame); if (it == m.end()) continue;
        got++;
        for (size_t k = 0; k < r.frames.size() && k < it->second.size(); k++) { if (r.frames[k].bits.empty()) continue; (r.frames[k].bits == it->second[k] ? same : bad)++; }
    }
    int listed = 0; for (auto& p : t.plpList) if (p.id == 1) listed = p.supported ? 1 : -1;
    printf("%-28s want %d: %d results %d same %d bad, unsupported %zu\n", c.name, c.wantPlp, got, same, bad, t.unsupported.size());
    const int minGot = c.wantPlp == 1 ? std::max(1, c.groups - 1) : c.groups * c.pI * c.iJump / 2;
    CHECK(got >= minGot && same >= 2 * minGot && bad == 0, "%s: PLP %d got %d same %d bad %d (need %d results)", c.name, c.wantPlp, got, same, bad, minGot);
    CHECK(listed == 1, "%s: PLP list still flags the inter-frame PLP as not decoded", c.name);
    for (auto& u : t.unsupported) CHECK(u.find("interleaving") == std::string::npos, "still flagged: %s", u.c_str());
}
int main() {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    run({"P_I 2, I_JUMP 1", 2, 1, 1, 0, 3});
    run({"P_I 2, I_JUMP 1, noise", 2, 1, 1, 30, 3});
    run({"P_I 4, I_JUMP 1", 4, 1, 1, 0, 2});
    run({"P_I 4, I_JUMP 1, noise", 4, 1, 1, 30, 2});
    run({"P_I 2, I_JUMP 2", 2, 2, 1, 0, 2});
    run({"P_I 2, I_JUMP 2, noise", 2, 2, 1, 30, 2});
    run({"P_I 4, I_JUMP 2", 4, 2, 1, 0, 2});
    run({"P_I 4, I_JUMP 2, noise", 4, 2, 1, 30, 2});
    run({"plain PLP beside, I_JUMP 2", 2, 2, 2, 30, 2});
    printf(fails ? "t2 interframe FAILED\n" : "t2 interframe passed\n");
    return fails ? 1 : 0;
}
