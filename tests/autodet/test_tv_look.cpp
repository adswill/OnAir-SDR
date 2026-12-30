// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The 20 ms look of the channel scan (autodet/tv_look.h): every OFDM and DTMB standard at the lowest C/N its receiver works at, with two
// echoes, 100 ppm of carrier and clock error and a DC line; and nothing in noise or in the edge of a strong neighbour.
#include "dect2/autodet/tv_look.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/resampler.h"
#include "dect2/dtmb/dtmb_gen.h"
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/isdbt/isdbt_gen.h"
#include "dect2/t2/t2gen.h"
#include "../common/impair.h"
#include <chrono>
#include <cstdio>
#include <functional>
#include <random>

using namespace dect2;
using namespace dect2::autodet;
using V = std::vector<cf32>;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)
static const double R = 10e6, SEC = 0.12;
static std::mt19937 rg(5);
static void ts(uint8_t* p) { p[0] = 0x47; for (int i = 1; i < 188; i++) p[i] = (uint8_t)rg(); p[1] &= 0x1F; }

static V finish(const V& x, double nat) {
    V y;
    if (nat == R) y = x;
    else { RationalResampler r; if (!r.configure(nat, R)) { printf("no resampler\n"); exit(1); } r.process(x.data(), x.size(), y); }
    double p = 0;
    for (const cf32& v : y) p += std::norm(v);
    for (cf32& v : y) v /= (float)std::sqrt(p / (double)y.size());
    return y;
}
template <class G> static V symbols(G&& next, double nat) {
    V a, s;
    while ((double)a.size() < nat * SEC) { s.clear(); next(s); a.insert(a.end(), s.begin(), s.end()); }
    return finish(a, nat);
}
static V dvbtSig(int mode, int guard, double bw) {
    dvbt::Params p; p.mode = mode; p.guard = guard; p.mod = 0; p.crHp = 0;
    dvbt::Generator g(p, ts);
    return symbols([&](V& s) { g.nextSymbol(s); }, bw * 8e6 / 7);
}
static V t2Sig(int s2, int gi, bool ext, int pp, int syms) {
    TxParams p; p.s2field1 = s2; p.giIdx = gi; p.ext = ext; p.pp = pp; p.dataSymbols = syms;
    T2Generator g(p);
    return symbols([&](V& s) { g.nextFrame(s); }, 64e6 / 7);
}
static V isdbtSig(int mode, int guard) {
    isdbt::Params p; p.mode = mode; p.guard = guard; p.bwMhz = 6; p.layer[0].segments = 13; p.layer[0].mod = isdbt::kQpsk;
    isdbt::Generator g(p, isdbt::countingSource());
    return symbols([&](V& s) { g.nextSymbol(s); }, isdbt::sampleRateFor(6));
}
static V dtmbSig(int header) {
    dtmb::SignalConfig c; c.rate = R; c.symbolRate = 7.56e6; c.snrDb = 200; c.tx.header = (dtmb::Header)header;
    dtmb::Signal s(c, ts);
    V a((size_t)(R * SEC));
    s.generate(a.data(), a.size());
    return finish(a, R);
}
static V ofdm(int fft, int guard, int carriers, double nat) {   // ATSC 3.0 and DAB by their numbers: random QPSK carriers
    Fft f(fft);
    return symbols([&](V& out) {
        V s((size_t)fft);
        for (int k = -carriers / 2; k <= carriers / 2; k++) if (k) s[(size_t)((k + fft) % fft)] = cf32((rg() & 1) ? 1.f : -1.f, (rg() & 1) ? 1.f : -1.f);
        f.inverse(s.data());
        out.assign(s.end() - guard, s.end());
        out.insert(out.end(), s.begin(), s.end());
    }, nat);
}

static V noise(size_t n, double rms, std::mt19937& g) {
    std::normal_distribution<float> d(0, (float)(rms / std::sqrt(2.0)));
    V x(n);
    for (cf32& v : x) v = cf32(d(g), d(g));
    return x;
}

struct Case { const char* name; V sig; double widthMhz, cn; LookMode mode; std::vector<double> widths; double cut; int std; bool sure; double chan; };

int main() {
    std::mt19937 g(58);
    std::uniform_real_distribution<double> phase(0, 6.28);
    const size_t n = (size_t)(R * 0.020);
    std::vector<Case> cases;
    cases.push_back({"DVB-T 8K 1/32", dvbtSig(1, 0, 8), 7.61, 3, LookMode::Dvb, {8}, 8, TvDvbt, false, 8});
    cases.push_back({"DVB-T 2K 1/4", dvbtSig(0, 3, 8), 7.61, 3, LookMode::Dvb, {8}, 8, TvDvbt, false, 8});
    cases.push_back({"DVB-T 8K 1/4, 7 MHz", dvbtSig(1, 3, 7), 6.66, 3, LookMode::Dvb, {8, 7, 6, 5, 1.7}, 8, TvDvbt, false, 7});
    cases.push_back({"DVB-T2 32K 1/8", t2Sig(5, 2, true, 1, 20), 7.77, 1, LookMode::Dvb, {8}, 8, TvDvbt2, true, 8});
    cases.push_back({"DVB-T2 32K 1/128", t2Sig(5, 4, true, 6, 20), 7.77, 1, LookMode::Dvb, {8}, 8, TvDvbt2, true, 8});
    cases.push_back({"ISDB-T mode 3 1/32", isdbtSig(3, 0), 5.57, 0, LookMode::Isdbt, {6}, 6, TvIsdbt, true, 6});
    cases.push_back({"ATSC 3.0 8K 192", ofdm(8192, 192, 6912, 6.912e6), 5.83, -1, LookMode::Atsc3, {6}, 6, TvAtsc3, true, 6});
    cases.push_back({"DTMB PN420", dtmbSig(0), 7.56, 0, LookMode::Dtmb, {8}, 8, TvDtmb, true, 8});
    cases.push_back({"DTMB PN595", dtmbSig(1), 7.56, 0, LookMode::Dtmb, {8}, 8, TvDtmb, true, 8});
    cases.push_back({"DTMB PN945", dtmbSig(2), 7.56, 0, LookMode::Dtmb, {8}, 8, TvDtmb, true, 8});
    cases.push_back({"DAB mode I", ofdm(2048, 504, 1536, 2.048e6), 1.536, 0, LookMode::Dab, {}, 1.6, TvUnknown, true, 1.536});
    const int trials = 25;
    for (Case& c : cases) {
        double low = 1e9, cpu = 0;
        int missed = 0, wrong = 0;
        for (int t = 0; t < trials; t++) {
            const size_t len = n + 600, o = g() % (c.sig.size() - len);
            V x(c.sig.begin() + (long)o, c.sig.begin() + (long)(o + len));
            impair::echo(x, 50, -1, phase(g));
            impair::echo(x, 120, -6, phase(g));
            x = impair::clock(x, (g() & 1) ? 100 : -100);
            impair::shift(x, (g() & 1) ? 80e3 : -80e3, R);
            double p = 0;
            for (const cf32& v : x) p += std::norm(v);
            p /= (double)x.size();
            const V nz = noise(x.size(), std::sqrt(p * R / (c.widthMhz * 1e6) / std::pow(10, c.cn / 10)), g);
            const cf32 dc = std::polar((float)std::sqrt(p * 10), (float)phase(g));
            for (size_t i = 0; i < x.size(); i++) x[i] += nz[i] + dc;
            const auto t0 = std::chrono::steady_clock::now();
            const TvLook k = lookTv(x.data(), std::min(n, x.size()), R, c.mode, c.cut, c.widths);
            cpu += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            low = std::min(low, k.z);
            if (!k.named()) missed++;
            else if (k.std != c.std || k.sure != c.sure || k.chanMhz != c.chan) wrong++;
        }
        printf("  %-22s %2.0f dB: lowest z %.1f, missed %d, wrong name %d of %d, %.0f ms each\n", c.name, c.cn, low, missed, wrong, trials, 1e3 * cpu / trials);
        CHECK(missed == 0 && wrong == 0, "%s is not found or named in 20 ms", c.name);
    }
    // nothing there: noise, and noise beside a neighbour 25 dB stronger than it on the next channel
    const V& strong = cases[0].sig;
    const struct { const char* name; LookMode m; double cut; std::vector<double> w; } none[] = {{"DVB", LookMode::Dvb, 8, {8, 7, 6, 5, 1.7}}, {"ISDB-T", LookMode::Isdbt, 6, {6}}, {"ATSC 3.0", LookMode::Atsc3, 6, {6}}, {"DTMB", LookMode::Dtmb, 8, {8}}, {"DAB", LookMode::Dab, 1.6, {}}};
    for (const auto& c : none) {
        double hi = 0, beside = 0;
        for (int t = 0; t < 30; t++) {
            V x = noise(n, 1, g);
            hi = std::max(hi, lookTv(x.data(), n, R, c.m, c.cut, c.w).z);
            if (t % 3) continue;
            // the next channel, 25 dB stronger: only its near side is inside the capture
            const int N = 1 << 17;
            const int up = (int)std::lround((c.cut / 2 + 3.95) * 1e6 / R * N);
            const size_t o = g() % (strong.size() - N);
            V nb(strong.begin() + (long)o, strong.begin() + (long)o + N), far(N);
            Fft f(N);
            f.forward(nb.data());
            for (int k = -N / 2; k + up < N / 2; k++) far[(size_t)((k + up + N) % N)] = nb[(size_t)((k + N) % N)] * (17.8f / N);
            f.inverse(far.data());
            for (int i = 0; i < N; i++) far[(size_t)i] += x[(size_t)i];
            beside = std::max(beside, lookTv(far.data(), far.size(), R, c.m, c.cut, c.w).z);
        }
        printf("  %-10s noise: z at most %.2f\n", c.name, std::max(hi, beside));
        CHECK(hi < kLookSign && beside < kLookSign, "%s: noise looks like a signal", c.name);
    }
    printf(fails ? "tv look: FAILED\n" : "tv look: ok\n");
    return fails ? 1 : 0;
}
