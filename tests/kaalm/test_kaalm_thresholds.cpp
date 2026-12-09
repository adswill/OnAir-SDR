// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M level decode threshold table: the lowest band SNR (1 dB grid) at which each level of the 2x24 profile converges in >= 95% of the
// superframes, for AWGN and moderate fading, with and without sample clock drift, aided channel passes on and off.
// A measurement, not a gate: it only runs when KAALM_THRESH=1 (KAALM_SF = superframes per point, default 20), otherwise it exits at once.
// Design targets (moderate fading): level 0 / 1 / 2 at 11 / 19 / 26 dB.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/receiver.h"
#include "hf_channel.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

using namespace dect2::kaalm;

static std::vector<float> tone(double seconds, int ch, uint64_t seed) {
    const size_t n = (size_t)(seconds * 48000);
    std::vector<float> x(n * ch);
    kaalmtest::Rng rng(seed);
    double lp = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = i / 48000.0;
        lp = 0.9 * lp + 0.1 * rng.gauss();
        const double v = 0.2 * std::sin(2 * M_PI * 330 * t) + 0.1 * std::sin(2 * M_PI * 663 * t) + 0.12 * lp;
        for (int c = 0; c < ch; c++) x[i * ch + c] = (float)v;
    }
    return x;
}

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
    if (!std::getenv("KAALM_THRESH")) { printf("kaalm thresholds: skipped (set KAALM_THRESH=1)\n"); return 0; }
    int SF = 20;
    if (const char* e = std::getenv("KAALM_SF")) SF = std::max(6, std::atoi(e));
    Generator g;
    g.setProfile(ProfileId::Layered2x24);
    SlotInput a, b;
    a.pcm = tone(2.4 * SF, 2, 1); a.name = "A"; a.callsign = "ABC123";
    b.pcm = tone(2.4 * SF, 1, 2); b.channels = 1; b.name = "B"; b.callsign = "XYZ789";
    g.setSlot(0, a); g.setSlot(1, b);
    const BroadcastProfile& p = g.profile();
    const OfdmConfig oc = ofdmConfigFor(p);
    const OfdmLayout lay(oc);
    const double bw = lay.bandwidthHz(), sigP = (double)oc.outRms * oc.outRms;
    const std::vector<float> tx = g.render();
    const size_t fs = (size_t)lay.frameSamples();
    const int nl = p.numLevels;

    struct Cfg { const char* name; bool fading; double ppm; };
    const Cfg cfgs[] = {{"AWGN", false, 0}, {"AWGN +50ppm", false, 50}, {"AWGN -50ppm", false, -50}, {"AWGN +100ppm", false, 100}, {"AWGN -100ppm", false, -100},
                        {"moderate", true, 0}, {"moderate +50ppm", true, 50}, {"moderate -100ppm", true, -100}};
    printf("level thresholds (dB band SNR, >=95%% of %d superframes; design moderate 11/19/26)\n", SF);
    printf("%-18s | aided off: L0  L1  L2 | aided on: L0  L1  L2\n", "channel");
    const char* only = std::getenv("KAALM_CFG");   // run only the rows whose name contains this text
    for (const Cfg& cf : cfgs) {
        if (only && std::string(cf.name).find(only) == std::string::npos) continue;
        printf("%-18s |", cf.name);
        for (int aided = 0; aided <= 1; aided++) {
            double th[kMaxLevels];
            for (int l = 0; l < nl; l++) th[l] = NAN;
            for (int snr = 4; snr <= 40; snr++) {
                std::vector<float> in(4000, 0.f);
                in.insert(in.end(), tx.begin(), tx.end());
                in.insert(in.end(), fs, 0.f);
                kaalmtest::Watterson w;
                w.fading = cf.fading; w.dopplerHz = 0.5; w.delayMs = 1.0;
                kaalmtest::Rng rng(500 + snr);
                const std::vector<float> y = drift(kaalmtest::applyChannel(in, w, snr, bw, rng, sigP), cf.ppm);
                KaalmReceiver rx(ProfileId::Layered2x24);
                rx.selectSlot(0);
                rx.setAidedPasses(aided);
                for (size_t i = 0; i < y.size(); i += 4800) rx.feed(y.data() + i, std::min<size_t>(4800, y.size() - i));
                const KaalmSlotStatus& s = rx.status().slots[0];
                bool all = true;
                for (int l = 0; l < nl; l++) {
                    if (std::isnan(th[l]) && s.levelOkCount[l] >= (uint64_t)std::ceil(0.95 * (SF - 1))) th[l] = snr;
                    all = all && !std::isnan(th[l]);
                }
                if (all) break;
            }
            for (int l = 0; l < nl; l++) { if (std::isnan(th[l])) printf("  >40"); else printf(" %4.0f", th[l]); }
            printf(" |");
        }
        printf("\n");
        fflush(stdout);
    }
    return 0;
}
