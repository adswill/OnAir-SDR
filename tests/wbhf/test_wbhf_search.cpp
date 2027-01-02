// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The watch for preambles of wideband HF data (core/include/dect2/wbhf/wbhf_search.h): every bandwidth is found at its place and frequency, at the noise of the
// weakest waveform, beside the eleven others; noise gives few hits, a plain carrier none; the cost.
#include "dect2/dsp/gen_util.h"
#include "dect2/wbhf/wbhf_gen.h"
#include "dect2/wbhf/wbhf_search.h"
#include <cmath>
#include <ctime>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::wbhf;
#include "../common/test_util.h"

namespace {

constexpr double kRate = 76800, kSymbol = kRate * kSymbolMs / 1000;   // samples, of a preamble channel symbol

std::vector<SearchBand> all(bool dial) {   // dial: the sub-carriers of an upper sideband radio, the widest one in the middle
    std::vector<SearchBand> v;
    for (const auto& b : bandwidths()) v.push_back({&b, dial ? (double)b.subCarrierHz - 24300 : 0.0});
    return v;
}
std::vector<Search::Hit> run(Search& s, const std::vector<cf32>& x) {
    std::vector<Search::Hit> h;
    for (size_t at = 0; at + (size_t)s.blockLen() <= x.size(); at += (size_t)s.hop()) s.block(&x[at], (int64_t)at, h);
    return h;
}
// White noise that gives `db` in the bandwidth of the waveform, for a signal of mean power 1
float sigma(int kHz, double db) { return (float)std::sqrt(std::pow(10, -db / 10) * kRate / (1000.0 * kHz) / 2); }

// One super-frame is enough to start, so one of the two has to be found every time; of all of them, 95 in a hundred.
void found() {
    int all2 = 0, seen = 0;
    for (const bool dial : {false, true}) {
        Search s;
        const auto bands = all(dial);
        s.configure(kRate, bands);
        for (size_t i = 0; i < bands.size(); i++) {
            const int kHz = bands[i].bw->kHz;
            for (const double hz : {-75.0, -19.0, 0.0, 56.0}) {
                GenConfig g;
                g.mode = {kHz, 0, Intl::Short, 7};
                g.superFrames = 2;
                const std::vector<uint8_t> msg(1, 0x55);
                auto x = samples(g, msg, kRate, bands[i].centreHz + hz);
                const size_t lead = 5000 + 977 * i;
                x.insert(x.begin(), lead, cf32());
                x.resize(x.size() + 40000);
                genutil::NoiseSource ns((uint32_t)(kHz * 100 + (int)hz + 80));
                ns.add(x.data(), x.size(), sigma(kHz, snrTarget(kHz, 0).awgnDb));
                s.reset();
                const double first = (double)lead + Modulator::kDelay * kRate / bands[i].bw->symbolRate;
                int right = 0;
                for (const auto& h : run(s, x))
                    for (int f = 0; f < 2; f++)
                        right |= (h.band == (int)i && !h.single && std::fabs(h.at - first - f * 18 * kSymbol) < 20 && std::fabs(h.hz - hz) < 38) << f;
                all2 += 2; seen += (right & 1) + (right >> 1);
                CHECK(right, "%d kHz%s, %+.0f Hz: no super-frame found", kHz, dial ? " under a dial" : "", hz);
            }
        }
    }
    std::printf("super-frames found at the noise of the weakest waveform: %d of %d\n", seen, all2);
    CHECK(seen >= 0.95 * all2, "super-frames found: %d of %d", seen, all2);
}

// The short preamble has the 3 symbol alone; 6 dB is enough for it in every bandwidth
void shortPreamble() {
    Search s;
    const auto bands = all(false);
    s.configure(kRate, bands);
    for (size_t i = 0; i < bands.size(); i++) {
        GenConfig g;
        g.mode = {bands[i].bw->kHz, 6, Intl::UltraShort, 7};
        g.superFrames = 1; g.shortFixed = true;
        const std::vector<uint8_t> msg(1, 0x55);
        auto x = samples(g, msg, kRate, 30.0);
        x.insert(x.begin(), 7000, cf32());
        x.resize(x.size() + 20000);
        genutil::NoiseSource ns((uint32_t)i + 1);
        ns.add(x.data(), x.size(), sigma(g.mode.kHz, 6));
        s.reset();
        bool right = false;
        for (const auto& h : run(s, x)) right |= h.band == (int)i && h.single && std::fabs(h.at - 7000 - Modulator::kDelay * kRate / bands[i].bw->symbolRate) < 20;
        CHECK(right, "%d kHz: the short preamble", g.mode.kHz);
    }
}

void nothing() {
    Search s;
    s.configure(kRate, all(false));
    const double secs = 30;
    std::vector<cf32> x((size_t)(secs * kRate));
    genutil::NoiseSource ns(5);
    ns.add(x.data(), x.size(), 0.1f);
    const clock_t t0 = clock();
    const auto h = run(s, x);
    const double cpu = (double)(clock() - t0) / CLOCKS_PER_SEC;
    std::printf("noise: %.1f hits a second to look at, %.4f CPU seconds per signal second for twelve bandwidths\n", (double)h.size() / secs, cpu / secs);
    CHECK((double)h.size() / secs < 12, "%zu hits in %.0f s of noise", h.size(), secs);
    for (size_t i = 0; i < x.size(); i++) x[i] = genutil::fastPolar(2 * math::kPi * 437.0 * (double)i / kRate);
    s.reset();
    const auto c = run(s, x);
    CHECK(c.empty(), "%zu hits on a carrier", c.size());
}

}   // namespace

int main() {
    found();
    shortPreamble();
    nothing();
    return testSummary("wbhf_search");
}
