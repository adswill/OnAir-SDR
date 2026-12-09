// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M data aided channel estimate (OfdmReceiver::demodulateFrameAided): frame error rate with the pilot-only estimate and with
// decoded cells fed back as extra pilots (two iterations), over a moderate and a fast Watterson channel. Prints the SNR at which
// each variant reaches 50 % frame errors and the gain in dB. KAALM_FRAMES=n frames per point (default 40).
#include "dect2/kaalm/ldpc_long.h"
#include "dect2/kaalm/ofdm.h"
#include "hf_channel.h"
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

struct Case { const char* name; int bps; LdpcRate rate; double doppler; double delayMs; double lo, hi; };

static double crossing(const std::vector<double>& snr, const std::vector<double>& fer) {
    for (size_t i = 0; i < snr.size(); i++)
        if (fer[i] <= 0.5) {
            if (i == 0) return snr[0];
            const double u = (fer[i - 1] - 0.5) / std::max(fer[i - 1] - fer[i], 1e-9);
            return snr[i - 1] + u * (snr[i] - snr[i - 1]);
        }
    return snr.back() + 1;
}

int main() {
    int frames = 40;
    if (const char* e = getenv("KAALM_FRAMES")) frames = std::max(4, atoi(e));
    const Case cases[] = {
        {"QPSK r1/2 moderate", 2, LdpcRate::R12, 0.5, 1.0, 0, 12},
        {"QPSK r1/2 fast", 2, LdpcRate::R12, 3.0, 1.0, 2, 18},
        {"16QAM r1/2 moderate", 4, LdpcRate::R12, 0.5, 1.0, 7, 20},
        {"16QAM r1/2 fast", 4, LdpcRate::R12, 3.0, 1.0, 6, 20},
    };
    printf("KAALM_AIDED case                 plain50%%  aided50%%  gain(dB)\n");
    for (const Case& cs : cases) {
        const LdpcLong lc(cs.rate, 192, 11);
        OfdmConfig c = ofdmPreset(4500, cs.bps, 1);
        for (c.nSymbols = 1; OfdmLayout(c).bitsPerFrame() < (size_t)lc.n(); c.nSymbols++) {}
        OfdmModulator mod(c);
        OfdmReceiver rx(c);
        const size_t bpf = mod.layout().bitsPerFrame();
        std::vector<double> snrs, ferP, ferA;
        for (double snr = cs.lo; snr <= cs.hi + 0.01; snr += 1.0) {
            int feP = 0, feA = 0;
            kaalmtest::Rng rng(500 + (int)(snr * 10) + cs.bps);
            for (int f = 0; f < frames; f++) {
                std::vector<uint8_t> info(lc.k()), cw(lc.n());
                for (auto& b : info) b = rng.next() & 1;
                lc.encode(info.data(), cw.data());
                std::vector<uint8_t> bits(bpf, 0);
                std::copy(cw.begin(), cw.end(), bits.begin());
                std::vector<float> fr = mod.modulateFrame(bits);
                const int lead = 300 + (int)(rng.next() % 1500);
                std::vector<float> tx(lead, 0.f);
                tx.insert(tx.end(), fr.begin(), fr.end());
                tx.insert(tx.end(), fr.begin(), fr.end());
                kaalmtest::Watterson w;
                w.fading = true; w.dopplerHz = cs.doppler; w.delayMs = cs.delayMs;
                w.cfoHz = (rng.uni() * 2 - 1) * 100.0;
                auto y = kaalmtest::applyChannel(tx, w, snr, mod.layout().bandwidthHz(), rng, (double)c.outRms * c.outRms);
                auto z = analyticSignal(y.data(), y.size());
                OfdmAcq a = rx.acquire(z);
                if (!a.found || std::abs(a.frameStart - lead) > 100) { feP++; feA++; continue; }
                OfdmFrame d = rx.demodulateFrame(z, a.frameStart, a.cfoHz);
                std::vector<uint8_t> hard(lc.n());
                std::vector<float> post(lc.n());
                lc.decode(d.llr.data(), post.data(), hard.data(), 50);
                bool ok = (hard == cw);
                if (!ok) feP++;
                // aided passes: confident bits of the decoder (converged or not) mark their cells as known
                for (int it = 0; it < 2 && !ok; it++) {
                    const int bps = c.bitsPerCell;
                    const size_t nc = mod.layout().dataCellsPerFrame();
                    std::vector<cf> cells(nc);
                    std::vector<uint8_t> known(nc, 0), b(bps);
                    for (size_t j = 0; j < nc; j++) {
                        bool kn = true;
                        for (int i = 0; i < bps; i++) {
                            const size_t idx = j * bps + i;
                            if (idx >= (size_t)lc.n()) { b[i] = 0; kn = false; continue; }
                            b[i] = post[idx] < 0;
                            if (std::fabs(post[idx]) < 3.f) kn = false;
                        }
                        cells[j] = qamMap(b.data(), bps);
                        known[j] = kn;
                    }
                    OfdmAid aid{&cells, &known};
                    OfdmFrame d2 = rx.demodulateFrameAided(z, a.frameStart, a.cfoHz, aid);
                    lc.decode(d2.llr.data(), post.data(), hard.data(), 50);
                    ok = (hard == cw);
                }
                if (!ok) feA++;
            }
            snrs.push_back(snr); ferP.push_back((double)feP / frames); ferA.push_back((double)feA / frames);
        }
        const double p50 = crossing(snrs, ferP), a50 = crossing(snrs, ferA);
        printf("KAALM_AIDED %-24s %7.1f  %8.1f  %7.2f\n", cs.name, p50, a50, p50 - a50);
        CHECK(a50 <= p50 + 0.5, "%s: aided estimate worse than plain (%.1f vs %.1f)", cs.name, a50, p50);
    }
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
