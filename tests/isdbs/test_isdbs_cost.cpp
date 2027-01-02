// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The decoder of the main signal looks first for the stretches without errors, which need no Viterbi decoder: its output is the same as that of
// the decoder over everything, at any strength of the signal, and a good signal costs a fraction. Against a chain of dependent products
// timed in the same program: the ratio says little about the machine and much about the code.
#include "dect2/common/stable_random.h"
#include "../../core/src/isdbs/isdbs_fec.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::isdbs;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < 0.3) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = threadCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

struct Frame {
    Layout L;
    std::vector<uint8_t> sent;               // of the one group
    std::vector<Cost> cost;
    std::vector<uint8_t> sign;
};

// a frame of 48 slots in one modulation; snrDb over 100: no noise. hole: this many symbols are lost (zeros), and one is a strong impulse
static Frame make(int mod, double snrDb, uint32_t seed, int hole) {
    Frame r;
    StreamCfg s;
    s.mod = mod; s.slots = kSlots; s.tsId = 1;
    Tmcc t;
    std::string err;
    CHECK(tmccFromStreams({s}, 0, t, &err), "%s", err.c_str());
    r.L.build(t);
    const Layout::Group& G = r.L.groups[0];
    std::mt19937 rng(seed);
    dect2::normal_distribution<float> nd(0.f, 1.f);
    r.sent.resize((size_t)(G.count / slotUnit(mod) * slotActive(mod) * kSlotBytes));
    for (auto& b : r.sent) b = (uint8_t)rng();
    uint8_t tm[kTmccCoded], hb[kHeaderBits];
    for (auto& b : tm) b = rng() & 1;
    headerBits(tm, 1, hb);
    std::vector<cf32> f((size_t)kFrameSyms);
    FrameEncoder enc;
    enc.encode(r.L, hb, {r.sent}, f.data());
    if (snrDb < 100) { const float a = (float)std::sqrt(std::pow(10.0, -snrDb / 10) / 2); for (auto& v : f) v += cf32(nd(rng) * a, nd(rng) * a); }
    if (hole) { const size_t at = 1000 + rng() % 30000; std::fill(f.begin() + (ptrdiff_t)at, f.begin() + (ptrdiff_t)at + hole, cf32(0, 0)); f[at + 3000] = cf32(7, -7); }
    r.cost.resize((size_t)r.L.totalSteps); r.sign.resize((size_t)r.L.totalSteps);
    headerCosts(f.data(), kHeaderBits, r.cost.data(), r.sign.data());
    groupCosts(r.L, 0, f.data(), 0, G.steps, &r.cost[(size_t)G.step0], &r.sign[(size_t)G.step0]);
    return r;
}

// ns for each step, over about 6 ms
static double stepNs(const Frame& f, void (*decode)(const Cost*, const uint8_t*, int, int, int, uint8_t*)) {
    std::vector<uint8_t> out(f.cost.size());
    const double t0 = threadCpuSecs();
    double t = t0;
    int n = 0;
    do { decode(f.cost.data(), f.sign.data(), (int)f.cost.size(), -1, -1, out.data()); n++; t = threadCpuSecs(); } while (t - t0 < 0.006);
    return (t - t0) * 1e9 / n / (double)f.cost.size();
}

int main() {
    // the same bits, cut out at any place with and without the states at the ends
    std::mt19937 rng(3);
    for (int mod : {(int)kTc8psk23, (int)kQpsk12, (int)kBpsk12, (int)kQpsk34, (int)kQpsk78}) {
        size_t steps = 0, differ = 0;
        for (double snr : {200., 20., 17., 15., 13., 10., 6., 2.}) for (int i = 0; i < 6; i++) {
            const Frame f = make(mod, snr, rng(), i >= 4 ? 400 : 0);
            const int total = (int)f.cost.size(), from = i ? (int)(rng() % 500) : 0, n = i == 5 ? 1 + (int)(rng() % 300) : total - from - (i ? (int)(rng() % 500) : 0);
            std::vector<uint8_t> a((size_t)n), b((size_t)n);
            const int start = i & 1 ? -1 : (int)(rng() & 63), end = i & 2 ? -1 : (int)(rng() & 63);   // (wrong ones too: both have to bend to them)
            viterbi16(&f.cost[(size_t)from], &f.sign[(size_t)from], n, start, end, a.data());
            viterbi16All(&f.cost[(size_t)from], &f.sign[(size_t)from], n, start, end, b.data());
            // inside lost symbols every path costs the same: any answer is as good there
            int lost = 0;
            for (int k = 0; k < n; k++) {
                const int16_t* c = f.cost[(size_t)(from + k)].c;
                lost = (c[0] | c[1] | c[2] | c[3]) == 0 ? 80 : lost - 1;
                bool ahead = false;
                for (int j = k; a[(size_t)k] != b[(size_t)k] && j < std::min(n, k + 80); j++) { const int16_t* d = f.cost[(size_t)(from + j)].c; ahead |= (d[0] | d[1] | d[2] | d[3]) == 0; }
                differ += a[(size_t)k] != b[(size_t)k] && lost <= 0 && !ahead;
            }
            steps += (size_t)n;
        }
        printf("  %-10s: %zu steps, %zu differ\n", modName(mod), steps, differ);
        CHECK(differ == 0, "%s: %zu of %zu steps differ from the decoder over everything", modName(mod), differ, steps);
    }

    // the byte decoder gives the very path of the 16 bit one, or says that it does not know
    for (int mod : {(int)kTc8psk23, (int)kQpsk12, (int)kBpsk12, (int)kQpsk34}) {
        int answers = 0, differ = 0, all = 0, silent = 0;   // silent: no answer though nothing forces a dear path
        for (double snr : {15., 12., 9., 7., 4., 0.}) for (int i = 0; i < 12; i++, all++) {
            const Frame f = make(mod, snr, rng(), i >= 9 ? 400 : 0);
            const int n = i == 3 || i == 7 ? (int)f.cost.size() - 200 : 1 + (int)(rng() % 900), from = (int)(rng() % 200);
            std::vector<uint8_t> a((size_t)n), b((size_t)n);
            const int start = i & 1 ? -1 : (int)(rng() & 63), end = i & 2 ? -1 : (int)(rng() & 63);
            if (!viterbi8(&f.cost[(size_t)from], &f.sign[(size_t)from], n, start, end, a.data())) { silent += (i == 3 || i == 7) && snr >= 7; continue; }
            answers++;
            viterbi16All(&f.cost[(size_t)from], &f.sign[(size_t)from], n, start, end, b.data());
            differ += a != b;
        }
        printf("  %-10s: the byte decoder answers %d of %d times, %d differ\n", modName(mod), answers, all, differ);
        CHECK(differ == 0 && answers > 0, "%s: %d of %d answers of the byte decoder differ", modName(mod), differ, answers);
        CHECK(mod != kTc8psk23 || silent == 0, "%s: the byte decoder has no answer for %d of 8 whole frames", modName(mod), silent);
    }
    {   // every length and every pair of states at the ends (the AVX2 decoder keeps the states in five orders in turn); an answer is only
        // excused where the best path costs more than a byte holds
        int differ = 0, silent = 0, answers = 0;
        const auto dear = [&](int most) { return (int16_t)std::min((int)(rng() % 64), most); };
        for (int i = 0; i < 6000; i++) {
            const int n = 1 + i % 70, start = i % 3 ? (int)(rng() & 63) : -1, end = i % 5 ? (int)(rng() & 63) : -1, most = 1 << (i % 7);
            std::vector<Cost> c((size_t)n);
            std::vector<uint8_t> z((size_t)n), a((size_t)n), b((size_t)n);
            for (auto& v : c) { v = Cost{{dear(most), dear(most), dear(most), dear(most)}}; v.c[rng() & 3] = 0; }
            for (auto& v : z) v = rng() & 15;
            viterbi16All(c.data(), z.data(), n, start, end, b.data());
            const bool known = viterbi8(c.data(), z.data(), n, start, end, a.data());
            answers += known;
            differ += known && a != b;
            unsigned s = (unsigned)start & 63;
            int cost = 0;
            for (int t = 0; t < n; t++) { cost += c[(size_t)t].c[convOut(s, b[(size_t)t] & 1)]; s = convNext(s, b[(size_t)t] & 1); }
            silent += !known && start >= 0 && (n >= 6 || end < 0) && cost < 255;
        }
        printf("  short stretches: %d answers, %d differ, %d missing\n", answers, differ, silent);
        CHECK(differ == 0, "%d answers of the byte decoder to short stretches differ", differ);
        CHECK(silent == 0 && answers > 3000, "the byte decoder has no answer to %d short stretches that fit into a byte (%d answers)", silent, answers);
    }
    {   // a path that costs more than a byte holds has to be noticed
        std::vector<Cost> c(64, Cost{{0, 2000, 2000, 2000}});
        std::vector<uint8_t> z(64, 0), o(64);
        CHECK(viterbi8(c.data(), z.data(), 64, 0, 0, o.data()), "the free path");
        CHECK(!viterbi8(c.data(), z.data(), 64, 63, 0, o.data()), "a path that costs thousands passed for one that fits into a byte");
    }

    const double chain = chainNs();
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    for (int mod : {(int)kTc8psk23, (int)kQpsk12}) {
        const Frame good = make(mod, 20, 7, 0), weak = make(mod, mod == kTc8psk23 ? 11 : 4, 8, 0);
        // in turns: the three are compared with each other, and a machine that slows down half way must not hit only one of them.
        // Many short turns: on a busy machine a quiet 6 ms is found far more often than a quiet 60 ms
        double g = 1e30, w = 1e30, all = 1e30;
        for (int k = 0; k < 60; k++) {
            g = std::min(g, stepNs(good, viterbi16) / chain);
            w = std::min(w, stepNs(weak, viterbi16) / chain);
            all = std::min(all, stepNs(weak, viterbi16All) / chain);
        }
        printf("  one product %.2f ns; %s: a step costs %.2f products at 20 dB, %.2f near the threshold, %.2f in the decoder over everything\n", chain, modName(mod), g, w, all);
        CHECK(g < 3.0 * room, "%s: a step of a good signal costs %.2f products", modName(mod), g);
        CHECK(g < 0.5 * all, "%s: a step of a good signal costs %.2f products, the decoder over everything %.2f", modName(mod), g, all);
        if (mod == kTc8psk23) CHECK(w < 0.85 * all, "%s: a step near the threshold costs %.2f products, the 16 bit decoder %.2f", modName(mod), w, all);
        CHECK(w < 1.15 * all, "%s: a step near the threshold costs %.2f products, the decoder over everything %.2f", modName(mod), w, all);
    }
    return testSummary("isdbs cost");
}
