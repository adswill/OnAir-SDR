// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The KAAL station mark never touches the preamble or the pilots, keeps the power of every symbol, stays inside its duty limit and
// always sends whole words.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/imprint.h"
#include "dect2/kaalm/profile.h"
#include "dect2/kaalm/receiver.h"
#include "hf_channel.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace dect2::kaalm;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

// ---- decode cost of the mark -------------------------------------------------------------------------------------------------------
// The mark is on (stress schedule: the fast word repeats back to back, about 4 times the real duty), the channel is AWGN. Fraction of the
// superframes in which every level of the 2x24 profile converged, with the receiver mask on and off.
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

struct DecodeRun {
    std::vector<float> tx;
    double bw = 0, sigP = 0;
    size_t fs = 0;
    int nl = 0, sf = 0;
    ImprintConfig sched;   // the schedule the receiver is told
};

static DecodeRun makeTx(bool mark, int flip, int sf, float dipDb = imprintStrengthDb(1)) {
    Generator g;
    g.setProfile(ProfileId::Layered2x24);
    SlotInput a, b;
    a.pcm = tone(2.4 * sf, 2, 1); a.name = "A"; a.callsign = "ABC123";
    b.pcm = tone(2.4 * sf, 1, 2); b.channels = 1; b.name = "B"; b.callsign = "XYZ789";
    g.setSlot(0, a); g.setSlot(1, b);
    ImprintConfig ic;
    ic.enabled = mark;
    ic.flip = flip != 0;
    ic.dipDb = dipDb;
    ic.periodSec[0] = ic.periodSec[1] = 1; ic.periodSec[2] = 1e9;   // the fast word back to back once the slow ones are over
    g.setImprint(ic);
    g.setCarouselPosition(40);   // 96 s in: past the first slow window
    DecodeRun r;
    const OfdmConfig oc = ofdmConfigFor(g.profile());
    const OfdmLayout lay(oc);
    r.bw = lay.bandwidthHz(); r.sigP = (double)oc.outRms * oc.outRms; r.fs = (size_t)lay.frameSamples(); r.nl = g.profile().numLevels; r.sf = sf;
    r.sched = ic;
    r.tx = g.render();
    return r;
}

// Fraction (0..1) of the frames in which the level converged, minimum over the levels.
static double allLevels(const DecodeRun& r, double snr, bool maskOn) {
    std::vector<float> in(4000, 0.f);
    in.insert(in.end(), r.tx.begin(), r.tx.end());
    in.insert(in.end(), r.fs, 0.f);
    kaalmtest::Watterson w;
    kaalmtest::Rng rng(500 + (uint64_t)std::lround(snr * 4));
    const std::vector<float> y = kaalmtest::applyChannel(in, w, snr, r.bw, rng, r.sigP);
    KaalmReceiver rx(ProfileId::Layered2x24);
    rx.selectSlot(0);
    rx.setImprintMask(maskOn);
    rx.setImprintSchedule(r.sched);
    for (size_t i = 0; i < y.size(); i += 4800) rx.feed(y.data() + i, std::min<size_t>(4800, y.size() - i));
    const KaalmSlotStatus& s = rx.status().slots[0];
    double worst = 1;
    for (int l = 0; l < r.nl; l++) worst = std::min(worst, (double)s.levelOkCount[l] / (r.sf - 2));
    return worst;
}

// Lowest SNR on a 0.5 dB grid at which every level converged in every superframe (the first two are the lock's).
static double threshold(const DecodeRun& r, bool maskOn, double from = 8, double to = 40) {
    for (double snr = from; snr <= to; snr += 0.5)
        if (allLevels(r, snr, maskOn) >= 0.999) return snr;
    return NAN;
}

int main() {
    if (std::getenv("KAALM_IMPRINT_SWEEP")) {   // a measurement: thresholds with the mark off, on with the mask and on without it
        const int sf = std::getenv("KAALM_SF") ? std::atoi(std::getenv("KAALM_SF")) : 8;
        if (const char* dl = std::getenv("KAALM_IMPRINT_DIP")) {   // dip depths to measure (comma list), masked only
            const double a = threshold(makeTx(false, 0, sf), true, 15, 40);
            std::printf("mark off %.1f\n", a);
            for (const char* q = dl; *q;) {
                char* e = nullptr;
                const float d = std::strtof(q, &e);
                const double b = threshold(makeTx(true, 0, sf, d), true, 15, 40);
                std::printf("dip %.1f dB: threshold %.1f, cost %.1f dB\n", d, b, b - a);
                std::fflush(stdout);
                q = *e ? e + 1 : e;
            }
            return 0;
        }
        const DecodeRun off = makeTx(false, 0, sf), on = makeTx(true, 0, sf), fl = makeTx(true, 1, sf);
        const double a = threshold(off, true), b = threshold(on, true), c = threshold(fl, true), d = threshold(on, false, 8, 44);
        std::printf("all-level threshold, dB: mark off %.1f | on, masked %.1f (cost %.1f) | on flipped, masked %.1f (cost %.1f) | on, no mask %.1f\n", a, b, b - a, c, c - a, d);
        return 0;
    }
    {   // decode cost: with the mark on all the time at Normal strength every level still converges 2.5 dB above the mark-off threshold (19 dB
        // here, AWGN, 8 superframes) once the receiver divides the mask out, and the upper levels fail without it
        const double offTh = 19.0, bound = 2.5;
        const DecodeRun off = makeTx(false, 0, 8), on = makeTx(true, 0, 8), fl = makeTx(true, 1, 8);
        CHECK(allLevels(off, offTh, true) >= 0.999);
        CHECK(allLevels(on, offTh + bound, true) >= 0.999);
        CHECK(allLevels(fl, offTh + bound, true) >= 0.999);
        CHECK(allLevels(on, offTh + bound, false) < 0.5);
        CHECK(allLevels(on, 40, false) < 0.5);   // the mask is needed at any SNR
        std::printf("decode cost checks done (mark on: %.2f, flipped: %.2f, no mask: %.2f at %.1f dB)\n", allLevels(on, offTh + bound, true), allLevels(fl, offTh + bound, true), allLevels(on, offTh + bound, false), offTh + bound);
    }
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
