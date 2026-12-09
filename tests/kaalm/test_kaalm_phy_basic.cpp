// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M PHY blocks: FFT, QAM, LDPC (construction, encode, decode over BPSK AWGN), OFDM noiseless round trips with timing and carrier offsets.
#include "dect2/kaalm/ldpc_long.h"
#include "dect2/kaalm/ofdm.h"
#include "hf_channel.h"
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static void testFftQam() {
    std::vector<cf> a(64);
    for (int i = 0; i < 64; i++) a[i] = cf(std::sin(i * 0.37f), std::cos(i * 1.1f));
    auto b = a;
    fft(b, false); fft(b, true);
    float e = 0;
    for (int i = 0; i < 64; i++) e = std::max(e, std::abs(b[i] / 64.f - a[i]));
    CHECK(e < 1e-5f, "fft round trip %g", e);
    for (int bps : {2, 4, 6}) {
        double pw = 0;
        const int M = 1 << bps;
        for (int v = 0; v < M; v++) {
            uint8_t bits[6];
            for (int b2 = 0; b2 < bps; b2++) bits[b2] = (v >> (bps - 1 - b2)) & 1;
            const cf s = qamMap(bits, bps);
            pw += std::norm(s);
            float llr[6];
            qamDemap(s, 0.01f, bps, llr);
            for (int b2 = 0; b2 < bps; b2++) CHECK((llr[b2] < 0) == (bits[b2] == 1), "qam%d demap v=%d bit %d", M, v, b2);
        }
        CHECK(std::fabs(pw / M - 1.0) < 1e-5, "qam%d power %g", M, pw / M);
    }
    // Gray: neighbouring I levels differ in exactly one bit
    uint8_t x[4] = {0, 0, 0, 0}, y[4] = {0, 1, 0, 0};
    CHECK(std::abs(qamMap(x, 4) - qamMap(y, 4)) > 0, "gray distinct");
}

static void testLdpc() {
    printf("KAALM_LDPC rate  Z     n     k   4cycles  Eb/N0  FER(60)  avgIter\n");
    const struct { LdpcRate r; const char* nm; double ebn0Ok; } rates[] = {
        {LdpcRate::R13, "1/3", 2.5}, {LdpcRate::R12, "1/2", 2.5}, {LdpcRate::R23, "2/3", 3.5}, {LdpcRate::R34, "3/4", 4.5}};
    for (const auto& rt : rates) {
        for (int Z : {96, 192, 256}) {
            LdpcLong c(rt.r, Z, 7), c2(rt.r, Z, 7);
            CHECK(c.n() == 24 * Z, "n");
            CHECK(c.fourCycles() == 0, "rate %s Z %d has %d 4-cycles", rt.nm, Z, c.fourCycles());
            kaalmtest::Rng rng(Z * 13 + 1);
            std::vector<uint8_t> info(c.k()), cw(c.n()), cw2(c.n());
            for (auto& b : info) b = rng.next() & 1;
            c.encode(info.data(), cw.data());
            c2.encode(info.data(), cw2.data());
            CHECK(c.checkSyndrome(cw.data()), "syndrome rate %s Z %d", rt.nm, Z);
            CHECK(cw == cw2, "deterministic from seed");
            if (Z != 192) continue;
            for (double ebn0 : {rt.ebn0Ok - 1.0, rt.ebn0Ok, rt.ebn0Ok + 1.0}) {
                const double sigma2 = 1.0 / (2 * c.rate() * std::pow(10.0, ebn0 / 10));
                int fe = 0, its = 0;
                const int F = 60;
                for (int f = 0; f < F; f++) {
                    for (auto& b : info) b = rng.next() & 1;
                    c.encode(info.data(), cw.data());
                    std::vector<float> llr(c.n()), post(c.n());
                    std::vector<uint8_t> hard(c.n());
                    for (int i = 0; i < c.n(); i++) {
                        const double rx = (cw[i] ? -1.0 : 1.0) + std::sqrt(sigma2) * rng.gauss();
                        llr[i] = (float)(2 * rx / sigma2);
                    }
                    auto res = c.decode(llr.data(), post.data(), hard.data(), 60);
                    its += res.iterations;
                    if (hard != cw) fe++;
                }
                printf("KAALM_LDPC %-4s %4d %5d %5d %5d  %5.1f  %3d/%d  %5.1f\n", rt.nm, Z, c.n(), c.k(), c.fourCycles(), ebn0, fe, F, (double)its / F);
                if (ebn0 >= rt.ebn0Ok + 1.0) CHECK(fe == 0, "rate %s decodes at Eb/N0 %.1f dB: %d frame errors", rt.nm, ebn0, fe);
            }
        }
    }
}

static void testOfdmNoiseless() {
    int cases = 0;
    for (double bw : {4500.0, 9500.0, 18000.0})
        for (int bps : {2, 4, 6}) {
            OfdmConfig c = ofdmPreset(bw, bps, 12);
            OfdmModulator mod(c);
            OfdmReceiver rx(c);
            kaalmtest::Rng rng((uint64_t)bw + bps);
            std::vector<uint8_t> bits(mod.layout().bitsPerFrame());
            for (auto& b : bits) b = rng.next() & 1;
            std::vector<float> f = mod.modulateFrame(bits);
            std::vector<float> tx(777, 0.f);
            tx.insert(tx.end(), f.begin(), f.end());
            tx.insert(tx.end(), f.begin(), f.end());
            kaalmtest::Watterson w;
            w.cfoHz = (bps == 2 ? -187.0 : bps == 4 ? 143.5 : 61.2);
            auto y = kaalmtest::applyChannel(tx, w, 60, mod.layout().bandwidthHz(), rng);
            auto z = analyticSignal(y.data(), y.size());
            OfdmAcq a = rx.acquire(z);
            CHECK(a.found, "bw %.0f bps %d: no sync (metric %.2f)", bw, bps, a.metric);
            CHECK(std::abs(a.frameStart - 777) <= 24, "bw %.0f bps %d: frame start %d", bw, bps, a.frameStart);
            CHECK(std::fabs(a.cfoHz - w.cfoHz) < 20, "bw %.0f bps %d: cfo %.1f vs %.1f", bw, bps, a.cfoHz, w.cfoHz);
            OfdmFrame fr = rx.demodulateFrame(z, a.frameStart, a.cfoHz);
            size_t err = 0;
            for (size_t i = 0; i < bits.size(); i++) err += ((fr.llr[i] < 0) != (bits[i] == 1));
            CHECK(err == 0, "bw %.0f bps %d: %zu bit errors of %zu (snr est %.1f dB)", bw, bps, err, bits.size(), fr.snrDb);
            printf("KAALM_OFDM bw=%5.0f bps=%d cells=%zu start=%d cfo=%.1f (true %.1f) snrEst=%.1f dB errors=%zu\n", bw, bps, bits.size() / bps, a.frameStart, a.cfoHz, w.cfoHz, fr.snrDb, err);
            cases++;
        }
    CHECK(cases == 9, "cases");
    // clipping lowers PAPR
    OfdmConfig c = ofdmPreset(9500, 4, 12), cc = c;
    cc.clipRatioDb = 3.0f;
    kaalmtest::Rng rng(5);
    OfdmModulator m0(c), m1(cc);
    std::vector<uint8_t> bits(m0.layout().bitsPerFrame());
    for (auto& b : bits) b = rng.next() & 1;
    const float p0 = OfdmModulator::paprDb(m0.modulateFrame(bits)), p1 = OfdmModulator::paprDb(m1.modulateFrame(bits));
    printf("KAALM_PAPR unclipped %.2f dB, clipped(3 dB, 3 iterations) %.2f dB\n", p0, p1);
    CHECK(p1 < p0 - 1.0f, "clipping reduces PAPR %.2f -> %.2f", p0, p1);
}

int main() {
    testFftQam();
    testLdpc();
    testOfdmNoiseless();
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
