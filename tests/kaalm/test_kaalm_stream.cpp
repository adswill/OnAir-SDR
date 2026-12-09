// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M continuous OFDM receiver (OfdmStream): a stream of LDPC-coded frames through AWGN / a Watterson channel with carrier offset,
// sample clock drift, a late join and a dropout. Prints how many of the sent frames decode and the tracker's estimates.
// KAALM_FRAMES=n sets the stream length in frames (default 10).
#include "dect2/kaalm/ldpc_long.h"
#include "dect2/kaalm/ofdm_stream.h"
#include "hf_channel.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <set>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

struct Scen { const char* name; bool fading; double snr, cfo, ppm; int cutFront; int gapFrame; };

// linear-interpolation resampler: output sample i reads input at i * (1 + ppm * 1e-6)
static std::vector<float> drift(const std::vector<float>& x, double ppm) {
    if (ppm == 0) return x;
    const double r = 1.0 + ppm * 1e-6;
    std::vector<float> y((size_t)((double)x.size() / r) - 2);
    for (size_t i = 0; i < y.size(); i++) {
        const double p = (double)i * r;
        const size_t k = (size_t)p;
        const float u = (float)(p - (double)k);
        y[i] = x[k] * (1 - u) + x[k + 1] * u;
    }
    return y;
}

int main() {
    int NF = 10;
    if (const char* e = getenv("KAALM_FRAMES")) NF = std::max(4, atoi(e));
    const LdpcLong code(LdpcRate::R12, 192, 11);
    OfdmConfig c = ofdmPreset(4500, 2, 1);
    for (c.nSymbols = 1; OfdmLayout(c).bitsPerFrame() < (size_t)code.n(); c.nSymbols++) {}
    OfdmModulator mod(c);
    const int F = mod.layout().frameSamples();
    const Scen sc[] = {
        {"awgn 8dB cfo+200", false, 8, 200, 0, 0, -1},
        {"awgn 8dB cfo-200", false, 8, -200, 0, 0, -1},
        {"awgn 8dB drift+50ppm", false, 8, 37, 50, 0, -1},
        {"awgn 8dB drift-50ppm", false, 8, -91, -50, 0, -1},
        {"moderate 22dB", true, 22, 120, 0, 0, -1},
        {"moderate 22dB drift", true, 22, -60, 50, 0, -1},
        {"awgn 8dB late join", false, 8, 80, 0, 7000, -1},
        {"awgn 8dB dropout", false, 8, 80, 0, 0, 4},
    };
    printf("KAALM_STREAM scenario               frames decoded  cfoEst   driftEst(ppm) relocks  x-realtime\n");
    for (size_t si = 0; si < sizeof(sc) / sizeof(sc[0]); si++) {
        const Scen& s = sc[si];
        kaalmtest::Rng rng(77 + si);
        std::vector<std::vector<uint8_t>> cws;
        std::vector<float> tx(500, 0.f);
        for (int f = 0; f < NF; f++) {
            std::vector<uint8_t> info(code.k()), cw(code.n());
            for (auto& b : info) b = rng.next() & 1;
            code.encode(info.data(), cw.data());
            std::vector<uint8_t> bits(mod.layout().bitsPerFrame(), 0);
            std::copy(cw.begin(), cw.end(), bits.begin());
            cws.push_back(cw);
            auto fr = mod.modulateFrame(bits);
            tx.insert(tx.end(), fr.begin(), fr.end());
        }
        tx.insert(tx.end(), 2000, 0.f);
        kaalmtest::Watterson w;
        w.fading = s.fading;
        w.cfoHz = s.cfo;
        std::vector<float> y = kaalmtest::applyChannel(drift(tx, s.ppm), w, s.snr, mod.layout().bandwidthHz(), rng, (double)c.outRms * c.outRms);
        if (s.gapFrame >= 0) {
            const size_t a = 500 + (size_t)s.gapFrame * F, b = a + (size_t)(1.6 * F);
            for (size_t i = a; i < b && i < y.size(); i++) y[i] = (float)(0.0 * y[i] + 1e-3 * rng.gauss());
        }
        OfdmStream st(c);
        const auto t0 = std::chrono::steady_clock::now();
        std::set<int> got;
        int popped = 0;
        for (size_t i = (size_t)s.cutFront; i < y.size(); i += 997) {
            st.feed(&y[i], std::min<size_t>(997, y.size() - i));
            OfdmStreamFrame of;
            while (st.pop(of)) {
                popped++;
                if (!of.good) continue;
                std::vector<uint8_t> hard(code.n());
                code.decode(of.frame.llr.data(), nullptr, hard.data(), 50);
                for (int f = 0; f < NF; f++) if (hard == cws[f]) got.insert(f);
            }
        }
        const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const double audioSec = (double)y.size() / c.fs;
        printf("KAALM_STREAM %-30s %3d/%-3d      %7.1f  %9.1f   %5llu  %9.1f\n", s.name, (int)got.size(), NF, st.status().cfoHz, st.status().driftPpm,
               (unsigned long long)st.status().relocks, audioSec / std::max(sec, 1e-9));
        (void)popped;
        int need = NF - 2;
        if (s.cutFront) need = NF - 3;
        if (s.gapFrame >= 0) need = NF - 5;
        CHECK((int)got.size() >= need, "%s: decoded %d of %d, need %d", s.name, (int)got.size(), NF, need);
        CHECK(audioSec / std::max(sec, 1e-9) > 5.0, "%s: too slow (%.1fx real time)", s.name, audioSec / std::max(sec, 1e-9));
    }
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
