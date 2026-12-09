// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M OFDM + LDPC chain: frame error rate and raw bit error rate against SNR, over AWGN and a "moderate" Watterson channel
// (two paths, 1 ms delay spread, 0.5 Hz Doppler spread), carrier offset random within +-200 Hz and random frame position.
// SNR is the band SNR (noise inside the occupied band); snr2500 is the same figure in a 2.5 kHz reference bandwidth.
// KAALM_FRAMES=n sets frames per point (default 16).
#include "dect2/kaalm/ldpc_long.h"
#include "dect2/kaalm/ofdm.h"
#include "hf_channel.h"
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

struct Profile { const char* name; double bw; int bps; LdpcRate rate; const char* rateName; };
struct Point { double fer, rawBer; int frames; };

static Point runPoint(const Profile& p, bool fading, double snrDb, int frames, uint64_t seed, int* nSymOut = nullptr) {
    const LdpcLong code(p.rate, 192, 11);
    OfdmConfig c = ofdmPreset(p.bw, p.bps, 1);
    for (c.nSymbols = 1; OfdmLayout(c).bitsPerFrame() < (size_t)code.n(); c.nSymbols++) {}
    if (nSymOut) *nSymOut = c.nSymbols;
    OfdmModulator mod(c);
    OfdmReceiver rx(c);
    const size_t bpf = mod.layout().bitsPerFrame();
    kaalmtest::Rng rng(seed);
    int fe = 0;
    double rawErr = 0, rawTot = 0;
    for (int f = 0; f < frames; f++) {
        std::vector<uint8_t> info(code.k()), cw(code.n());
        for (auto& b : info) b = rng.next() & 1;
        code.encode(info.data(), cw.data());
        std::vector<uint8_t> bits(bpf, 0);
        std::copy(cw.begin(), cw.end(), bits.begin());
        std::vector<float> fr = mod.modulateFrame(bits);
        const int lead = 200 + (int)(rng.next() % 2000);
        std::vector<float> tx(lead, 0.f);
        tx.insert(tx.end(), fr.begin(), fr.end());
        tx.insert(tx.end(), fr.begin(), fr.end());   // a second frame behind it, as in a stream
        kaalmtest::Watterson w;
        w.fading = fading;
        w.cfoHz = (rng.uni() * 2 - 1) * 200.0;
        auto y = kaalmtest::applyChannel(tx, w, snrDb, mod.layout().bandwidthHz(), rng, (double)c.outRms * c.outRms);
        auto z = analyticSignal(y.data(), y.size());
        OfdmAcq a = rx.acquire(z);
        bool ok = false;
        if (a.found && std::abs(a.frameStart - lead) < 100) {
            OfdmFrame d = rx.demodulateFrame(z, a.frameStart, a.cfoHz);
            for (int i = 0; i < code.n(); i++) rawErr += ((d.llr[i] < 0) != (cw[i] == 1));
            rawTot += code.n();
            std::vector<uint8_t> hard(code.n());
            code.decode(d.llr.data(), nullptr, hard.data(), 50);
            ok = (hard == cw);
        } else { rawErr += code.n() * 0.5; rawTot += code.n(); }
        if (!ok) fe++;
    }
    return {(double)fe / frames, rawTot > 0 ? rawErr / rawTot : 0.5, frames};
}

int main() {
    int frames = 16;
    if (const char* e = getenv("KAALM_FRAMES")) frames = std::max(1, atoi(e));
    const Profile profs[] = {
        {"4.5k QPSK", 4500, 2, LdpcRate::R12, "1/2"},
        {"4.5k 16QAM", 4500, 4, LdpcRate::R12, "1/2"},
        {"9.5k QPSK", 9500, 2, LdpcRate::R13, "1/3"},
        {"18k 16QAM", 18000, 4, LdpcRate::R23, "2/3"},
        {"9.5k 64QAM", 9500, 6, LdpcRate::R34, "3/4"},
    };
    // conservative SNRs (band SNR, dB) where every frame must decode, per profile: {AWGN, moderate fading}
    const double okAwgn[] = {10, 17, 8, 20, 29};
    const double okFade[] = {16, 24, 14, 32, 99};
    printf("KAALM_CHAIN profile       rate nSym channel   bandSNR snr2500  FER     rawBER\n");
    for (size_t pi = 0; pi < 5; pi++) {
        const Profile& p = profs[pi];
        for (int fading = 0; fading < 2; fading++) {
            const double lo = fading ? okFade[pi] - 12 : okAwgn[pi] - 8;
            for (double snr = lo; snr <= (fading ? okFade[pi] : okAwgn[pi]) + 0.01; snr += 4) {
                if (fading && okFade[pi] > 90) break;
                int ns = 0;
                Point pt = runPoint(p, fading, snr, frames, 1000 + pi * 17 + (int)snr, &ns);
                printf("KAALM_CHAIN %-12s %-4s %4d %-8s %7.1f %7.1f  %5.2f  %.4f\n", p.name, p.rateName, ns, fading ? "moderate" : "awgn", snr,
                       kaalmtest::snr2500(snr, p.bw), pt.fer, pt.rawBer);
                if (snr >= (fading ? okFade[pi] : okAwgn[pi]) - 0.01) CHECK(pt.fer == 0.0, "%s %s must decode at %.1f dB: FER %.2f", p.name, fading ? "fading" : "awgn", snr, pt.fer);
            }
        }
    }
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
