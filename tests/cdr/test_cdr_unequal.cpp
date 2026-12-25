// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CDR unequal-protection decoding tests (issue #1069):
//  1. Real-world pattern: SI b31 = 0 (!uniform) with rateHi = rateLo = 3/4 and uniform 3/4 LDPC codewords.
//  2. Mixed-rate UEP + live uninterrupted transitions (UEP -> uniform -> UEP without rx.reset()).
//  3. Unchanged-SI rate-map reconfiguration (cw0 header keeps its old rate while later codewords change rates).
//  4. Fallback-rate discovery when neither rateHi nor rateLo in SI matches the actual codeword rates.
//  5. Manual resync clears learned UEP state and re-acquires cleanly.
//  6. Sustained noisy 30-codeword 64-QAM !uniform reception stays bounded well within real time and reports muxBad/notes cleanly.
#include "dect2/cdr/cdr_defs.h"
#include "dect2/cdr/cdr_gen.h"
#include "dect2/cdr/cdr_rx.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2;
#include "../common/test_util.h"

namespace {

void feedTx(CdrTransmitter& tx, CdrReceiver& rx, int subframes, float noiseSigma = 0.f, uint32_t seed = 1) {
    std::vector<cf32> sub;
    uint32_t s = seed ? seed : 1;
    auto randf = [&]() -> float {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        return (float)((int)(s & 0xFFFF) - 32768) / 32768.f;
    };
    for (int i = 0; i < subframes; i++) {
        tx.nextSubframe(sub);
        if (noiseSigma > 0.f) {
            for (auto& v : sub) v += cf32(noiseSigma * randf(), noiseSigma * randf());
        }
        rx.feed(sub.data(), sub.size());
    }
}

void testSiRoundTrip() {
    cdr::SysInfo si;
    si.uniform = false;
    si.hier = 0;
    si.rateHi = 3;
    si.rateLo = 2;
    uint8_t bits[cdr::kSiBits] = {};
    cdr::siToBits(si, bits);
    cdr::SysInfo out;
    CHECK(cdr::siFromBits(bits, out), "SI CRC valid");
    CHECK(!out.uniform && out.rateHi == 3 && out.rateLo == 2, "SI preserves !uniform and rateLo");
}

void testIssue1069SameRate() {
    CdrTxConfig cfg;
    cfg.tm = 1;
    cfg.sm = 9;
    cfg.alloc = 1;
    cfg.msdMod = cdr::kQpsk;
    cfg.sdiMod = cdr::kQpsk;
    cfg.rate = 3;
    cfg.uniform = false;
    cfg.rateLo = 3;
    cfg.serviceA = 0x02BD;
    cfg.serviceB = 0x02BF;
    CdrTransmitter tx(cfg);
    CHECK(tx.ok(), "issue #1069 config valid");
    if (!tx.ok()) return;

    CdrReceiver rx;
    rx.setListen(0);
    rx.configure(cdr::kFs);
    feedTx(tx, rx, 14, 0.05f, 11);

    CdrTelemetry tl;
    rx.telemetry(tl, 0);
    CHECK(tl.state == 3 && tl.siValid && !tl.uniform && tl.rate == 3 && tl.rateLo == 3,
          "issue #1069 SI decoded (state=%d uniform=%d rate=%d rateLo=%d)", tl.state, tl.uniform ? 1 : 0, tl.rate, tl.rateLo);
    CHECK(tl.muxOk >= 2 && tl.muxBad == 0 && tl.blocksBad == 0 && tl.blocksOk >= 20,
          "issue #1069 service frames decoded (muxOk=%llu muxBad=%llu blocksOk=%llu blocksBad=%llu)",
          (unsigned long long)tl.muxOk, (unsigned long long)tl.muxBad, (unsigned long long)tl.blocksOk, (unsigned long long)tl.blocksBad);
    CHECK(tl.capacityBytes == tx.plan().capacityBytes, "issue #1069 capacity %d == %d", tl.capacityBytes, tx.plan().capacityBytes);
    CHECK(tl.services.size() == 3 && tl.services[0].id == 0x02BD && tl.services[1].id == 0x02BF &&
          tl.services[0].seen && tl.services[1].seen && tl.services[0].audioUnits == 30 && tl.services[1].audioUnits == 20,
          "issue #1069 services decoded");
    CHECK(tl.notes.empty(), "issue #1069 no warning note once decoded");
}

void testLiveTransitionsAndUnchangedSiReconfig() {
    CdrTxConfig cfgA;
    cfgA.tm = 1;
    cfgA.sm = 1;
    cfgA.alloc = 1;
    cfgA.msdMod = cdr::kQpsk;
    cfgA.sdiMod = cdr::kQpsk;
    cfgA.rate = 2;       // 1/2
    cfgA.rateLo = 3;     // 3/4
    cfgA.uniform = false;
    cfgA.cwRates = {2, 2, 2, 2, 3, 3, 3, 3, 3, 3};   // 7488 bytes
    CdrTransmitter txA(cfgA);
    CHECK(txA.ok() && txA.plan().capacityBytes == 7488, "mixed UEP A valid");
    if (!txA.ok()) return;

    CdrReceiver rx;
    rx.setListen(0);
    rx.configure(cdr::kFs);
    feedTx(txA, rx, 14, 0.05f, 22);

    CdrTelemetry tl;
    rx.telemetry(tl, 0);
    CHECK(tl.state == 3 && !tl.uniform && tl.muxOk >= 2 && tl.muxBad == 0 && tl.capacityBytes == 7488,
          "UEP A decoded (muxOk=%llu cap=%d)", (unsigned long long)tl.muxOk, tl.capacityBytes);

    // 1. Live transition WITHOUT rx.reset(): UEP -> uniform b31=1 (rate 3/4 = 8640 bytes)
    CdrTxConfig cfgU = cfgA;
    cfgU.uniform = true;
    cfgU.rate = 3;
    cfgU.rateLo = 0;
    cfgU.cwRates.clear();
    CdrTransmitter txU(cfgU);
    CHECK(txU.ok() && txU.plan().capacityBytes == 8640, "uniform valid");
    if (!txU.ok()) return;
    const uint64_t muxBeforeU = tl.muxOk;
    feedTx(txU, rx, 16, 0.05f, 23);
    rx.telemetry(tl, 0);
    CHECK(tl.uniform && tl.muxOk >= muxBeforeU + 2 && tl.capacityBytes == 8640,
          "live UEP -> uniform decoded without reset (muxOk=%llu cap=%d)", (unsigned long long)tl.muxOk, tl.capacityBytes);

    // 2. Live transition WITHOUT rx.reset(): uniform -> UEP A (7488 bytes)
    const uint64_t muxBeforeA2 = tl.muxOk;
    feedTx(txA, rx, 16, 0.05f, 24);
    rx.telemetry(tl, 0);
    CHECK(!tl.uniform && tl.muxOk >= muxBeforeA2 + 2 && tl.capacityBytes == 7488,
          "live uniform -> UEP A decoded without reset (muxOk=%llu cap=%d)", (unsigned long long)tl.muxOk, tl.capacityBytes);

    // 3. Unchanged-SI rate-map change WITHOUT rx.reset(): cw0 keeps rate 2 (mux header can still parse!),
    //    while cw4..cw7 change from rate 3 to rate 2 (new capacity 6336 bytes). Stale cache must invalidate and re-learn.
    CdrTxConfig cfgB = cfgA;
    cfgB.cwRates = {2, 2, 2, 2, 2, 2, 2, 2, 3, 3};   // 8 * 4608 + 2 * 6912 = 50688 bits = 6336 bytes
    cfgB.text = "UEP rate map B";
    CdrTransmitter txB(cfgB);
    CHECK(txB.ok() && txB.plan().capacityBytes == 6336, "mixed UEP B valid");
    if (!txB.ok()) return;
    feedTx(txB, rx, 30, 0.05f, 25);   // 3 bad frames invalidate stale cache, subsequent frame re-learns 6336 bytes
    rx.telemetry(tl, 0);
    const uint64_t muxMidB = tl.muxOk;
    const uint64_t badMidB = tl.blocksBad;
    feedTx(txB, rx, 12, 0.05f, 26);   // verify continued muxOk growth and payload recovery on the re-learned map
    rx.telemetry(tl, 0);
    const bool payloadB = tl.services.size() == 3 && !tl.services[0].streams.empty() &&
                          tl.services[0].streams[0].bitrate == txB.plan().rateA && tl.services[2].text == cfgB.text;
    CHECK(!tl.uniform && tl.capacityBytes == 6336 && tl.muxOk >= muxMidB + 2 &&
          tl.blocksBad == badMidB && payloadB && tl.notes.empty(),
          "unchanged-SI rate-map change re-learned and decoding (cap=%d muxOk=%llu->%llu bad=%llu->%llu payload=%d notes=%zu)",
          tl.capacityBytes, (unsigned long long)muxMidB, (unsigned long long)tl.muxOk,
          (unsigned long long)badMidB, (unsigned long long)tl.blocksBad, (int)payloadB, tl.notes.size());

    // 4. Manual resync clears learned UEP cache: switch back to UEP A (7488 bytes, identical SI) across resync
    //    and confirm immediate re-learning with zero stale-map LDPC failures.
    const uint64_t muxBeforeResync = tl.muxOk;
    const uint64_t badBeforeResync = tl.blocksBad;
    const uint64_t muxBadBeforeResync = tl.muxBad;
    rx.resync();
    feedTx(txA, rx, 18, 0.05f, 27);
    rx.telemetry(tl, 0);
    const bool payloadA = tl.services.size() == 3 && !tl.services[0].streams.empty() &&
                          tl.services[0].streams[0].bitrate == txA.plan().rateA && tl.services[2].text == cfgA.text;
    CHECK(tl.resyncs >= 1 && tl.muxOk >= muxBeforeResync + 2 && tl.capacityBytes == 7488 && payloadA &&
          tl.blocksBad == badBeforeResync && tl.muxBad == muxBadBeforeResync,
          "manual resync cleared UEP cache and re-acquired UEP A cleanly (resyncs=%llu muxOk=%llu cap=%d payload=%d blocksBad=%llu->%llu muxBad=%llu->%llu)",
          (unsigned long long)tl.resyncs, (unsigned long long)tl.muxOk, tl.capacityBytes, (int)payloadA,
          (unsigned long long)badBeforeResync, (unsigned long long)tl.blocksBad,
          (unsigned long long)muxBadBeforeResync, (unsigned long long)tl.muxBad);
}

void testFallbackRateDiscoveryNotInSi() {
    CdrTxConfig cfg;
    cfg.tm = 1;
    cfg.sm = 1;
    cfg.alloc = 1;
    cfg.msdMod = cdr::kQpsk;
    cfg.sdiMod = cdr::kQpsk;
    cfg.rate = 0;       // SI advertises 1/4 + 1/4, neither matches actual {2,..,3}
    cfg.rateLo = 0;
    cfg.uniform = false;
    cfg.cwRates = {2, 2, 2, 2, 3, 3, 3, 3, 3, 3};
    CdrTransmitter tx(cfg);
    CHECK(tx.ok(), "fallback-rate UEP config valid");
    if (!tx.ok()) return;

    CdrReceiver rx;
    rx.setListen(0);
    rx.configure(cdr::kFs);
    feedTx(tx, rx, 14, 0.05f, 31);

    CdrTelemetry tl;
    rx.telemetry(tl, 0);
    CHECK(tl.state == 3 && !tl.uniform && tl.muxOk >= 2 && tl.muxBad == 0 && tl.capacityBytes == 7488,
          "fallback-rate discovery succeeded (muxOk=%llu muxBad=%llu cap=%d)",
          (unsigned long long)tl.muxOk, (unsigned long long)tl.muxBad, tl.capacityBytes);
}

void testSustainedNoisyUnequalBudgetAndTelemetry() {
    CdrTxConfig cfg;
    cfg.tm = 1;
    cfg.sm = 1;
    cfg.alloc = 1;
    cfg.msdMod = cdr::k64Qam;   // 30 codewords per logical frame
    cfg.sdiMod = cdr::kQpsk;
    cfg.rate = 3;
    cfg.rateLo = 3;
    cfg.uniform = false;
    CdrTransmitter tx(cfg);
    CHECK(tx.ok(), "noisy 64QAM UEP config valid");
    if (!tx.ok()) return;

    CdrReceiver rx;
    rx.setListen(0);
    rx.configure(cdr::kFs);
    const int subframes = 24;   // 3.84 s of signal (~5 logical frames)
    const double signalSecs = subframes * 0.16;
    const auto t0 = std::chrono::steady_clock::now();
    feedTx(tx, rx, subframes, 0.65f, 44);
    const double wallSecs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    CdrTelemetry tl;
    rx.telemetry(tl, 0);
    printf("sustained noisy 64QAM !uniform: %.2f s signal in %.3f s wall (%.1fx RT), muxBad=%llu blocksBad=%llu cap=%d\n",
           signalSecs, wallSecs, signalSecs / std::max(wallSecs, 1e-6),
           (unsigned long long)tl.muxBad, (unsigned long long)tl.blocksBad, tl.capacityBytes);
    CHECK(tl.siOk >= 8 && tl.muxOk == 0 && tl.muxBad >= 2 && tl.blocksBad == tl.muxBad && tl.capacityBytes == 0 && !tl.notes.empty(),
          "noisy UEP telemetry accurate (siOk=%llu muxOk=%llu muxBad=%llu blocksBad=%llu cap=%d notes=%zu)",
          (unsigned long long)tl.siOk, (unsigned long long)tl.muxOk, (unsigned long long)tl.muxBad,
          (unsigned long long)tl.blocksBad, tl.capacityBytes, tl.notes.size());
    CHECK(wallSecs < signalSecs * 0.5, "noisy 30-cw UEP stayed well under real-time budget (%.3f s for %.2f s)", wallSecs, signalSecs);
}

} // namespace

int main() {
    testSiRoundTrip();
    testIssue1069SameRate();
    testLiveTransitionsAndUnchangedSiReconfig();
    testFallbackRateDiscoveryNotInSi();
    testSustainedNoisyUnequalBudgetAndTelemetry();
    printf("cdr_unequal: %s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
