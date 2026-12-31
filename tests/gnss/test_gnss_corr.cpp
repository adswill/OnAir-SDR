// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The inner step of the satellite search (GnssCorrelator) against its definition computed the plain way, and the work of a search counted: two code
// periods that are added in phase cost one transform, not two.
#include "dect2/gnss/gnss_acq.h"
#include "dect2/gnss/gnss_codes.h"
#include "dect2/common/stable_random.h"
#include "dect2/dsp/dsp_compat.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void correlatorMatchesDefinition() {
    std::mt19937 rng(5);
    dect2::normal_distribution<float> g(0.f, 1.f);
    for (int lg = GnssCorrelator::kMinLog2; lg <= GnssCorrelator::kMaxLog2; lg++) {
        const int N = 1 << lg;
        std::vector<float> xr(N), xi(N), cr(N), ci(N), P(N), yr(N), yi(N);
        for (int i = 0; i < N; i++) { xr[i] = g(rng); xi[i] = g(rng); cr[i] = g(rng); ci[i] = g(rng); }
        GnssCorrelator c;
        c.init(lg);
        for (int q : {0, 1, -1, 7, -170, N / 2 - 2, -(N / 2 - 2)}) {
            std::fill(P.begin(), P.end(), 3.f);             // it adds to what is there
            c.addPower(xr.data(), xi.data(), cr.data(), ci.data(), q, P.data());
            for (int f = 0; f < N; f++) {
                const int h = ((f + q) % N + N) % N;
                yr[f] = xr[h] * cr[f] + xi[h] * ci[f]; yi[f] = xi[h] * cr[f] - xr[h] * ci[f];
            }
            fftSplit(yr.data(), yi.data(), lg, true);
            double mean = 0, err = 0;
            for (int i = 0; i < N; i++) { const double w = (double)yr[i] * yr[i] + (double)yi[i] * yi[i]; mean += w / N; err = std::max(err, std::fabs(w + 3.0 - P[i])); }
            CHECK(err < 2e-5 * mean, "N %d, shift %d: the power is off by %.1e of the mean", N, q, err / mean);
        }
    }
}

// a search over samples with one satellite: found where it is, with the transforms the plan needs
static void searchWork(bool pairs) {
    const int N = 4096, prn = 7;
    const double doppler = 2250, phase = 1234, fs = 4.096e6;
    uint8_t chips[kGpsCaLen];
    gpsCaChips(prn, chips);
    GnssAcqConfig ac;
    ac.fftLog2 = 12; ac.blocks = 16; ac.qMin = -8; ac.qMax = 7; ac.prns = {prn}; ac.coherentPairs = pairs;
    ac.replica = [&](int, cf32* out, int n) { for (int i = 0; i < n; i++) out[i] = cf32(chips[((int64_t)i * 2 + 1) * kGpsCaLen / (2 * (int64_t)n)] ? -1.f : 1.f, 0.f); return true; };
    GnssAcq acq;
    acq.init(ac);
    GnssBand band;
    band.init(fs, 0, fs, (size_t)1 << 18);
    std::mt19937 rng(11);
    dect2::normal_distribution<float> g(0.f, 1.f);
    std::vector<cf32> x(N * 40);
    for (size_t i = 0; i < x.size(); i++) {
        double ph = std::fmod(((double)i - phase) * (1 + doppler / kGpsL1Hz) / N, 1.0);
        if (ph < 0) ph += 1;
        const float a = chips[(int)(ph * kGpsCaLen) % kGpsCaLen] ? -0.12f : 0.12f;
        const double w = 2 * M_PI * std::fmod(doppler * (double)i / fs, 1.0);
        x[i] = cf32(a * (float)std::cos(w) + g(rng), a * (float)std::sin(w) + g(rng));
    }
    band.process(x.data(), x.size());
    std::vector<GnssAcqHit> hits;
    int units = 0;
    for (int i = 0; i < 1000 && acq.rounds() == 0; i++) units += acq.work(band, 200, [](int) { return false; }, hits);
    CHECK(hits.size() == 1 && std::fabs(hits[0].dopplerHz - doppler) < 150, "pairs %d: %zu hits, Doppler %.0f Hz", pairs, hits.size(), hits.empty() ? 0.0 : hits[0].dopplerHz);
    // 16 bins of 1 kHz, four offsets, 16 periods
    const uint64_t cells = 16 * 4 * 16;
    CHECK(acq.transforms() == (pairs ? cells / 2 : cells), "pairs %d: %llu inverse transforms for %llu cells", pairs, (unsigned long long)acq.transforms(), (unsigned long long)cells);
    CHECK(units == 64 + 1 + (int)cells, "pairs %d: the plan counts %d units, which sets when a satellite's turn comes", pairs, units);
}

int main() {
    correlatorMatchesDefinition();
    searchWork(true);
    searchWork(false);
    if (!fails) printf("gnss_corr: all passed\n");
    return fails ? 1 : 0;
}
