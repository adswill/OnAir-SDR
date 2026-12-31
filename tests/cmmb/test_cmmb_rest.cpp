// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CMMB without a signal: the search for the beacon costs little on noise, and still finds every beacon that the plain search finds. It works the
// coherence of the two copies of the sync out only where a limit from sums over blocks says that it can reach the threshold; next to an impulse
// that limit has to be wide, or the beacon between two of them is missed.
#include "dect2/cmmb/cmmb_ofdm.h"
#include "dect2/cmmb/cmmb_testkit.h"
#include "../common/cpu_time.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>

using namespace dect2;
using namespace dect2::cmmb;

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("FAIL line %d: %s  ", __LINE__, #c); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void addNoise(std::vector<cf32>& x, double rms, uint32_t seed) {
    std::mt19937 rng(seed);
    dect2::normal_distribution<float> nd(0.f, (float)(rms / std::sqrt(2.0)));
    for (auto& v : x) { const float a = nd(rng), b = nd(rng); v += cf32(a, b); }
}

struct Got { int good = 0, wrong = 0; double cpu = 0; };
static Got receive(const std::vector<cf32>& x, size_t block, int times = 1) {
    Got g;
    CmmbReceiver rx;
    rx.configure(10e6, 8);
    rx.setConfig(kit::makeSignal().tx);
    rx.setDecoderThreads(0);
    rx.setLossless(true);
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        for (size_t i = 0; i < n; i++) {
            uint32_t number = 0xFFFFFFFFu;
            if (checkTestPacket(p + 188 * i, 1, &number)) g.good++; else g.wrong++;
        }
    });
    const double t0 = threadCpuSecs();
    for (int k = 0; k < times; k++)
        for (size_t at = 0; at < x.size(); at += block) rx.feed(x.data() + at, std::min(block, x.size() - at));
    rx.flush();
    g.cpu = threadCpuSecs() - t0;
    return g;
}

int main() {
    const double rms = 0.22;   // of the signal
    SignalConfig sc = kit::makeSignal(Modulation::Qpsk, LdpcRate::Half, RsCode::R224, 200);
    std::vector<cf32> clean((size_t)(1.0 * sc.rate));
    Signal(sc, testPacketSource(1)).generate(clean.data(), clean.size());

    // ---- the cost, against the one of a signal on the same machine: noise used to cost more than the reception, now a fraction
    {
        std::vector<cf32> noise((size_t)10e6, cf32(0, 0)), sig = clean;
        addNoise(noise, rms, 1);
        addNoise(sig, rms * std::pow(10.0, -25 / 20.0), 2);
        const double n = receive(noise, 16384, 4).cpu / 4, s = receive(sig, 16384, 2).cpu / 2;
        printf("noise %.4f of a core, a signal %.4f\n", n, s);
        CHECK(n < 0.5 * s, "noise costs %.4f, a signal %.4f", n, s);
    }

    // ---- a beacon between two impulses: the coherence is high at a few places only. The buffer begins at every place against the
    // blocks. The next beacon is a slot later, so finding that one instead shows; the impulses move the place itself by some samples.
    {
        const size_t slot = (size_t)geometry().slotSamples, body = slot + 408, over = body + 4096;
        std::vector<cf32> x(clean.begin(), clean.begin() + (std::ptrdiff_t)(3 * slot));
        addNoise(x, rms * 0.1, 3);
        for (size_t i = 0; i < 50; i++) {   // 5 us, 60 dB above the signal
            x[body - 1 - i] += cf32((float)(1000 * rms), 0);
            x[over + 8 + i] += cf32(0, (float)(1000 * rms));
        }
        int right = 0;
        for (size_t cut = 0; cut < 64; cut++) {
            const size_t from = slot / 2 + cut;
            Sync sync;
            std::vector<int> symbols;
            int at = -1;
            if (sync.find(x.data() + from, 2 * slot, 10e6, symbols, at) && std::abs((long)at + (long)from - (long)slot) <= 64) right++;
        }
        printf("beacon between two impulses: %d of 64\n", right);
        CHECK(right == 64, "%d of 64 beacons found between two impulses", right);
    }

    // ---- a signal that begins in the noise is received from its start, whatever the blocks it comes in; impulses, NaN and values whose power is
    // beyond a float do not change that
    {
        const size_t lead = 3137000;
        std::vector<cf32> x(lead, cf32(0, 0));
        x.insert(x.end(), clean.begin(), clean.end());
        addNoise(x, rms * std::pow(10.0, -15 / 20.0), 4);
        std::vector<cf32> bad = x, struck = x;
        for (size_t i = 1000; i < lead; i += 70001) bad[i] = (i & 1) ? cf32(NAN, INFINITY) : cf32(1e25f, -1e25f);
        std::mt19937 rng(5);
        dect2::normal_distribution<float> nd(0.f, (float)(10 * rms));
        for (size_t at = 12345; at + 50 < x.size(); at += 100000) for (size_t i = 0; i < 50; i++) { const float a = nd(rng), b = nd(rng); struck[at + i] += cf32(a, b); }
        struct { const char* name; const std::vector<cf32>* x; size_t block; } runs[] = {
            {"blocks of 777", &x, 777}, {"blocks of 1000000", &x, 1000000}, {"NaN and huge values before", &bad, 16384}, {"impulses 5 us, +20 dB", &struck, 16384}};
        for (const auto& r : runs) {
            const Got g = receive(*r.x, r.block);
            printf("%-28s %d good, %d wrong\n", r.name, g.good, g.wrong);
            CHECK(g.good >= 3200 && g.wrong == 0, "%s: %d good, %d wrong", r.name, g.good, g.wrong);
        }
    }

    printf(failures ? "%d FAILED\n" : "ok\n", failures);
    return failures ? 1 : 0;
}
