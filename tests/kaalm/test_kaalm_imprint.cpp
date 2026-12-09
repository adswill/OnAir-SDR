// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The KAAL station mark never touches the preamble or the pilots, keeps the power of every symbol, stays inside its duty limit and
// always sends whole words.
#include "dect2/kaalm/imprint.h"
#include "dect2/kaalm/profile.h"
#include <cmath>
#include <cstdio>

using namespace dect2::kaalm;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main() {
    const OfdmConfig oc = ofdmConfigFor(profileById(ProfileId::Layered2x24));
    const OfdmLayout L(oc);
    const int K = oc.numCarriers, perFrame = oc.nSymbols + 1;
    const int frames = 260;   // 624 s: more than one full 600 s schedule cycle
    for (float dip : {4.f, 7.f, 10.f}) {
        ImprintConfig ic;
        ic.dipDb = dip;
        ic.enabled = true;
        const Imprint imp(ic);
        int active = 0;
        double minGainDb = 0, maxPowerRatio = 0;
        int runScale = -1, runCol = 0, runLen = 0;
        for (int f = 0; f < frames; f++)
            for (int t = 0; t < perFrame; t++) {
                std::vector<cf> X(K), ref(K);
                for (int k = 0; k < K; k++) {
                    ref[k] = (t > 0 && L.isPilot(t - 1, k)) ? L.pilotValue(t - 1, k) : (t == 0 ? L.preambleValue(k) : cf(0.7071f, -0.7071f));
                    X[k] = ref[k];
                }
                imp.shape((uint64_t)f, t, X, L);
                double pin = 0, pout = 0;
                for (int k = 0; k < K; k++) {
                    const bool fixedCell = t == 0 || L.isPilot(t - 1, k);
                    if (fixedCell) CHECK(X[k] == ref[k]);
                    pin += std::norm(ref[k]);
                    pout += std::norm(X[k]);
                    if (!fixedCell && X[k] != ref[k]) minGainDb = std::min(minGainDb, 20 * std::log10((double)std::abs(X[k]) / std::abs(ref[k])));
                }
                maxPowerRatio = std::max(maxPowerRatio, pout / pin);
                const Imprint::Where w = imp.locate((uint64_t)f * perFrame + t);
                if (w.scale >= 0) {
                    active++;
                    // windows are whole: columns run 0..22 in order, each held for symPerCol symbols
                    if (runScale == w.scale && w.col >= runCol) { if (w.col != runCol) { CHECK(w.col == runCol + 1); runCol = w.col; } }
                    else { CHECK(runScale < 0 || runLen == imp.windowSymbols(runScale)); CHECK(w.col == 0); runScale = w.scale; runCol = 0; runLen = 0; }
                    runLen++;
                } else if (runScale >= 0) {
                    CHECK(runLen == imp.windowSymbols(runScale));
                    runScale = -1;
                }
            }
        const double duty = (double)active / (frames * perFrame);
        std::printf("dip %.0f dB: duty %.3f, deepest dip %.2f dB, max symbol power ratio %.4f\n", dip, duty, minGainDb, maxPowerRatio);
        CHECK(duty > 0.05 && duty <= 0.30);
        CHECK(maxPowerRatio <= 1.005);
        CHECK(minGainDb < -dip + 0.05 && minGainDb > -dip - 0.05);
    }
    // disabled: untouched
    ImprintConfig off;
    off.enabled = false;
    const Imprint offImp(off);
    std::vector<cf> X(K, cf(1, 0));
    offImp.shape(0, 5, X, L);
    for (int k = 0; k < K; k++) CHECK(X[k] == cf(1, 0));
    std::printf(fails ? "FAILED\n" : "OK\n");
    return fails ? 1 : 0;
}
