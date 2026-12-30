// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T2, 32K, guard interval 19/128, PP2, 64QAM 2/3 rotated, through two equal paths half a guard interval apart, at 20.7 dB C/N. The phase and timing of
// the symbols were followed from one symbol to the next, and the errors of those steps added up over the frame: this signal needed about 24 dB
// (with the true channel 17.4 dB). Every FEC block of the frames after the first three must come out as sent. Simulated signal.
#include "dect2/t2/t2gen.h"
#include "dect2/t2/t2rx.h"
#include "dect2/common/stable_random.h"
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <vector>
using namespace dect2;
int main() {
    const double bw = 8, fn = nativeRateHz(bw), cn = 20.7, cfo = 137;
    const int frames = 8, lead = 6000;
    TxParams tp; tp.s1 = 0; tp.s2field1 = 5; tp.giIdx = 5; tp.ext = true; tp.pp = 1; tp.payload = true; tp.plpMod = 2; tp.plpCod = 2; tp.plpRot = true;
    tp.dataSymbols = 20; tp.plpBlocksMax = 0; tp.plpTi = 3; tp.l1Mod = 1;
    T2Generator g(tp);
    std::vector<cf32> tx, f;
    std::map<int, std::vector<std::vector<uint8_t>>> sent;
    for (int i = 0; i < frames; i++) { g.nextFrame(f); sent[i] = g.lastBbFrames(); tx.insert(tx.end(), f.begin(), f.end()); }
    double pw = 0; for (auto& v : tx) pw += std::norm(v); pw /= (double)tx.size();
    const size_t d = (size_t)(g.guard() / 2);
    const cf32 echo = std::polar(1.f, 1.1f);
    std::vector<cf32> rx(tx.size() + lead + 2 * (size_t)(g.fftN() + g.guard()) + 8000);
    for (size_t i = 0; i < tx.size(); i++) { rx[lead + i] += tx[i] * 0.70710678f; rx[lead + d + i] += tx[i] * echo * 0.70710678f; }
    std::mt19937 rng(5); dect2::normal_distribution<float> nd(0.f, 1.f);
    const float sg = (float)std::sqrt(pw * g.fftN() / g.carriers() / std::pow(10.0, cn / 10) / 2);
    for (size_t i = 0; i < rx.size(); i++) rx[i] = rx[i] * std::polar(1.f, (float)(2 * M_PI * std::fmod(cfo * (double)i / fn, 1.0))) + cf32(nd(rng), nd(rng)) * sg;
    T2Receiver r; r.configure(fn, bw); r.setBlocking(true);
    std::vector<PlpResult> out; r.setPlpCallback([&](const PlpResult& q) { out.push_back(q); });
    RxTelemetry t; uint64_t q = 0;
    for (size_t o = 0; o < rx.size(); o += 1 << 17) { r.feed(rx.data() + o, std::min<size_t>(1 << 17, rx.size() - o)); r.waitDecoded(); r.telemetry(t, q); }
    r.waitDecoded(); r.telemetry(t, q);
    int good = 0, want = 0;
    for (int i = 3; i < frames; i++) want += (int)sent[i].size();
    for (auto& p : out) if (p.t2Frame >= 3 && p.t2Frame < frames) for (size_t i = 0; i < p.frames.size() && i < sent[p.t2Frame].size(); i++) good += !p.frames[i].bits.empty() && p.frames[i].bits == sent[p.t2Frame][i];
    printf("%s: %d of %d blocks\n", good == want && want > 0 ? "ok" : "FAIL", good, want);
    return good == want && want > 0 ? 0 : 1;
}
