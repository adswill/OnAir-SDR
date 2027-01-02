// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio against the faults of REAL_WORLD_CHECKLIST.md, applied with tests/common/impair.h (written independently of the receiver) to the generator's
// clean signal: 50 ppm tuning errors (+-5.4 kHz in band II; AM: a few hundred Hz), +-100 ppm sample clocks, swapped I/Q, NaN samples, a USB
// drop, and one combined case per band (worst offset, +80 ppm, an echo and 8-bit clipping).
#include "dect2/hdr/hdr_gen.h"
#include "dect2/common/stable_random.h"
#include "dect2/hdr/hdr_rx.h"
#include "../common/impair.h"
#include "../common/jobs.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <cstdlib>
#include <string>
#include <vector>
#include "dect2/hdr/hdr_phy.h"
#include "dect2/hdr/hdr_fec.h"
using namespace dect2;
using testjobs::jprintf;
static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

static const double kRate = 1e6;

static std::vector<cf32> clean(int mode, double secs, double analogDb = 0) {
    SynthConfig sc;
    sc.mode = 23; sc.modeOpt[0] = mode; sc.snrDb = 30; sc.modeVal[0] = analogDb;
    auto syn = makeHdrSynth(sc, kRate);
    std::vector<cf32> x((size_t)(secs * kRate));
    syn->generate(x.data(), x.size());
    return x;
}

static void check(const char* what, int mode, const std::vector<cf32>& x, double cfo = std::numeric_limits<double>::quiet_NaN(), unsigned maxBad = 3) {
    HdrReceiver rx;
    rx.configure(kRate);
    if (getenv("HDR_LOG")) rx.setLogCallback([](const std::string& m) { fprintf(stderr, "LOG %s\n", m.c_str()); });
    for (size_t i = 0; i < x.size(); i += 20000) rx.feed(x.data() + i, std::min<size_t>(20000, x.size() - i));
    HdrTelemetry t;
    rx.telemetry(t, 0);
    jprintf("%-44s state %d band %d, CFO %+7.1f Hz, P1 %llu ok %llu bad, call sign '%s'\n", what, t.state, t.band, t.cfoHz, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad,
            t.callSign.c_str());
    CHECK(t.state == 3 && t.band == (mode == 1 ? 2 : 1) && t.blocksOk >= (mode == 1 ? 10u : 5u) && t.blocksBad <= maxBad && !t.callSign.empty(), "%s", what);
    if (!std::isnan(cfo)) CHECK(std::fabs(t.cfoHz - cfo) < 20, "%s: CFO %.1f, sent %.1f", what, t.cfoHz, cfo);
}

// keeps only lo..hi Hz (a complex band-pass FIR, 401 taps): what is left when a neighbour's filter or an interferer takes one sideband
static std::vector<cf32> band(const std::vector<cf32>& x, double lo, double hi) {
    const int H = 200;
    const double fc = (hi - lo) / 2 / kRate, f0 = (hi + lo) / 2 / kRate;
    std::vector<cf32> h(2 * H + 1);
    for (int k = -H; k <= H; k++) {
        const double sinc = k == 0 ? 2 * fc : std::sin(2 * M_PI * fc * k) / (M_PI * k);
        const double w = 0.42 + 0.5 * std::cos(M_PI * k / H) + 0.08 * std::cos(2 * M_PI * k / H);
        h[(size_t)(k + H)] = (float)(sinc * w) * std::polar(1.f, (float)(2 * M_PI * f0 * k));
    }
    std::vector<cf32> y(x.size());
    // a block of outputs for one tap after the other: four plain sums the compiler runs in vectors
    constexpr size_t B = 512;
    const float* px = reinterpret_cast<const float*>(x.data());
    for (size_t n0 = (size_t)H; n0 + (size_t)H < x.size(); n0 += B) {
        const size_t m = std::min(B, x.size() - (size_t)H - n0);
        float a[2 * B] = {}, b[2 * B] = {};   // the sums with the taps' real and imaginary parts
        for (int k = -H; k <= H; k++) {
            const float *p = px + 2 * (n0 - (size_t)k), hr = h[(size_t)(k + H)].real(), hi = h[(size_t)(k + H)].imag();
            for (size_t i = 0; i < 2 * m; i++) a[i] += hr * p[i];
            for (size_t i = 0; i < 2 * m; i++) b[i] += hi * p[i];
        }
        for (size_t i = 0; i < m; i++) y[n0 + i] = cf32(a[2 * i] - b[2 * i + 1], a[2 * i + 1] + b[2 * i]);
    }
    return y;
}

// The station gone for longer than a whole P1 frame: the frame that was lost must not be delivered as a repeat of the one before it
struct FrameSink : hdr::L1Sink {
    std::vector<std::vector<uint8_t>> frames;
    int syncs = 0;
    void pids(const uint8_t*) override {}
    bool transfer(const uint8_t* b, int n, int channel) override { if (!channel) frames.emplace_back(b, b + n); return true; }
    void blockSync() override { syncs++; }
};
static void longDropouts() {
    SynthConfig sc;
    sc.mode = 23; sc.snrDb = 30;
    auto syn = makeHdrSynth(sc, hdr::kRateFm);
    std::vector<cf32> x((size_t)(9 * hdr::kRateFm));
    syn->generate(x.data(), x.size());
    int delivered = 0, repeated = 0;
    for (int k = 0; k < 16; k++) {   // the start moves by a block each time, through a whole frame: the sync can give up exactly between two frames
        const double at = 3 + k * 0.0929;
        auto y = x;
        std::fill_n(y.begin() + (std::ptrdiff_t)(at * hdr::kRateFm), (size_t)(2.4 * hdr::kRateFm), cf32());
        FrameSink sink;
        hdr::FmRx rx(&sink);
        for (size_t i = 0; i < y.size(); i += 20000) rx.feed(y.data() + i, std::min<size_t>(20000, y.size() - i));
        delivered += (int)sink.frames.size();
        for (size_t i = 1; i < sink.frames.size(); i++) repeated += sink.frames[i] == sink.frames[i - 1];
    }
    jprintf("dropouts of 2.4 s: %d frames, %d repeated\n", delivered, repeated);
    CHECK(delivered >= 48 && repeated == 0, "a frame repeated in place of a lost one");
}

int main() {
    testjobs::Jobs jobs;
    const double fmSecs = 12, amSecs = 16;
    for (double hz : {5400.0, -5400.0}) jobs.add([=] {
        auto x = clean(0, fmSecs); impair::shift(x, hz, kRate);
        char b[64]; snprintf(b, sizeof b, "FM, tuning error %+.0f Hz", hz);
        check(b, 0, x, hz);
    });
    for (double hz : {400.0, -400.0}) jobs.add([=] {
        auto x = clean(1, amSecs); impair::shift(x, hz, kRate);
        char b[64]; snprintf(b, sizeof b, "AM, tuning error %+.0f Hz", hz);
        check(b, 1, x, hz);
    });
    for (int m : {0, 1}) for (double ppm : {-100.0, 100.0}) jobs.add([=] {
        auto x = impair::clock(clean(m, m ? amSecs : fmSecs), ppm); impair::shift(x, 150, kRate);
        char b[64]; snprintf(b, sizeof b, "%s, sample clock %+.0f ppm", m ? "AM" : "FM", ppm);
        check(b, m, x);
    });
    for (int m : {0, 1}) jobs.add([=] {   // decided well before the 12 s of the last resort: AM at once, FM after three failed P1 frames
        auto x = clean(m, 16); impair::shift(x, 230, kRate); impair::swapIq(x);
        check(m ? "AM, swapped I/Q" : "FM, swapped I/Q", m, x, std::numeric_limits<double>::quiet_NaN(), m ? 3 : 4);
    });
    // analog host louder or quieter than nominal (digital sidebands at -30 and -10 dBc), AM host +6 dB
    for (double db : {10.0, -10.0}) jobs.add([=] {
        auto x = clean(0, fmSecs, db); impair::shift(x, 900, kRate);
        char b[64]; snprintf(b, sizeof b, "FM, analog %+.0f dB against the digital part", db);
        check(b, 0, x);
    });
    jobs.add([=] { auto x = clean(1, amSecs, 6); check("AM, analog +6 dB", 1, x); });
    // one digital sideband gone (a neighbour on the other side, or its filter), and one buried under a strong neighbour
    jobs.add([=] { auto x = band(clean(0, fmSecs), -230000, 100000); check("FM, upper sideband missing", 0, x); });
    jobs.add([=] { auto x = band(clean(0, fmSecs), -100000, 230000); check("FM, lower sideband missing", 0, x); });
    for (double jamDb : {20.0, 30.0}) jobs.add([=] {   // a neighbour (first-adjacent FM) 20 or 30 dB above the upper digital sideband, on top of it
        auto x = clean(0, fmSecs);
        std::vector<cf32> z(x.size());
        std::mt19937 rng(9);
        dect2::normal_distribution<float> g(0.f, 1.f);
        for (auto& v : z) v = cf32{g(rng), g(rng)};
        z = band(z, 125000, 205000);
        const auto up = band(x, 129000, 199000);
        double pj = 0, ps = 0;
        for (size_t i = 0; i < x.size(); i++) { pj += std::norm(z[i]); ps += std::norm(up[i]); }
        const float k = (float)std::sqrt(std::pow(10.0, jamDb / 10) * ps / pj);
        for (size_t i = 0; i < x.size(); i++) x[i] += k * z[i];
        char b[64]; snprintf(b, sizeof b, "FM, upper sideband under a neighbour +%.0f dB", jamDb);
        check(b, 0, x);
    });
    for (double jamDb : {6.0, 15.0, 25.0}) jobs.add([=] {   // FM stations on both neighbouring channels, each this much above the digital sideband under it
        auto x = clean(0, fmSecs);
        const auto up = band(x, 129000, 199000);
        double ps = 0;
        for (const cf32& v : up) ps += std::norm(v);
        const float level = (float)std::sqrt(std::pow(10.0, jamDb / 10) * ps / (double)x.size());
        std::mt19937 rng(11);
        dect2::normal_distribution<float> g(0.f, 1.f);
        for (double off : {200000.0, -200000.0}) {
            double phase = 0, sound = 0;
            for (size_t i = 0; i < x.size(); i++) {
                const double t = (double)i / kRate;
                sound += 0.09 * (g(rng) - sound);
                const double m = std::max(-1.0, std::min(1.0, 0.45 * std::sin(2 * M_PI * 900 * t) + 0.8 * sound + 0.1 * std::sin(2 * M_PI * 19000 * t)));
                phase = std::fmod(phase + 2 * M_PI * (off + 75000 * m) / kRate, 2 * M_PI);
                x[i] += level * cf32((float)std::cos(phase), (float)std::sin(phase));
            }
        }
        char b[64]; snprintf(b, sizeof b, "FM, a station on both sides, +%.0f dB", jamDb);
        check(b, 0, x);
    });
    jobs.add(longDropouts);
    for (int ms : {120, 500}) jobs.add([=] {   // the station gone for a moment (a bridge, a building) in every P1 frame of 1.5 s, only noise there
        auto x = clean(0, fmSecs);
        std::mt19937 rng(13);
        dect2::normal_distribution<float> g(0.f, 1.f);
        double p = 0;
        for (const cf32& v : x) p += std::norm(v);
        const float level = (float)std::sqrt(p / (double)x.size() / 2 * 1e-3);
        const size_t every = (size_t)(1.7 * kRate), len = (size_t)(ms * 1e-3 * kRate);
        for (size_t at = (size_t)(0.9 * kRate); at < x.size(); at += every)
            for (size_t i = at; i < std::min(at + len, x.size()); i++) x[i] = level * cf32(g(rng), g(rng));
        char b[64]; snprintf(b, sizeof b, "FM, dropouts of %d ms", ms);
        check(b, 0, x);
    });
    // clicks: a power line (regular, 50 or 200 us long) and ignition (irregular, 5 us), this much above the whole station
    struct Clicks { double perSec, us, db; bool regular; };
    for (Clicks c : {Clicks{100, 50, 20, true}, Clicks{100, 200, 30, true}, Clicks{1000, 5, 20, false}}) jobs.add([=] {
        auto x = clean(0, fmSecs);
        impair::noise(x, 25);
        std::mt19937 rng(17);
        dect2::normal_distribution<float> g(0.f, 1.f);
        double p = 0;
        for (const cf32& v : x) p += std::norm(v);
        const float level = (float)std::sqrt(p / (double)x.size() / 2 * std::pow(10.0, c.db / 10));
        const double len = c.us * 1e-6 * kRate;
        for (double at = 0.013 * kRate; at + len < (double)x.size();) {
            for (int i = 0; i < (int)len; i++) x[(size_t)at + (size_t)i] += level * (float)std::exp(-3 * i / len) * cf32(g(rng), g(rng));
            at += c.regular ? kRate / c.perSec : len + kRate / c.perSec * 2 * (double)(rng() >> 8) / (1 << 24);
        }
        char b[64]; snprintf(b, sizeof b, "FM, %.0f clicks a second of %.0f us, +%.0f dB", c.perSec, c.us, c.db);
        check(b, 0, x);
    });
    jobs.add([=] {   // AM: a power line, 100 clicks a second of 50 us, 30 dB above the station
        auto x = clean(1, amSecs);
        std::mt19937 rng(19);
        dect2::normal_distribution<float> g(0.f, 1.f);
        double p = 0;
        for (const cf32& v : x) p += std::norm(v);
        const float level = (float)std::sqrt(p / (double)x.size() / 2 * 1e3);
        for (size_t at = 13000; at + 50 < x.size(); at += 10000)
            for (int i = 0; i < 50; i++) x[at + (size_t)i] += level * std::exp(-0.06f * (float)i) * cf32(g(rng), g(rng));
        check("AM, 100 clicks a second of 50 us, +30 dB", 1, x);
    });
    jobs.add([=] {   // AM: 20 other stations as strong on the band, whose sum has peaks of its own
        auto x = clean(1, amSecs);
        double p = 0;
        for (const cf32& v : x) p += std::norm(v);
        const double level = std::sqrt(p / (double)x.size());
        for (int k = 0; k < 20; k++) {
            const double hz = (k < 10 ? -1 : 1) * (40e3 + 30e3 * (k % 10)) + 3 * k, tone = 300 + 110 * k;
            for (size_t i = 0; i < x.size(); i++) {
                const double t = (double)i / kRate;
                x[i] += cf32(std::polar(level * (1 + 0.6 * std::sin(2 * M_PI * tone * t)), std::fmod(2 * M_PI * hz * t, 2 * M_PI)));
            }
        }
        check("AM, among 20 stations as strong", 1, x);
    });
    jobs.add([=] {
        auto x = clean(0, fmSecs);
        for (size_t i = 0; i < 4000; i++) x[(size_t)(3 * kRate) + i] = cf32(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
        check("FM, NaN and infinite samples", 0, x);
    });
    jobs.add([=] { auto x = clean(0, 20); impair::skip(x, 77777); impair::drop(x, (size_t)(4 * kRate), 31415); check("FM, start mid-frame, samples lost", 0, x); });
    jobs.add([=] {
        auto x = impair::clock(clean(0, fmSecs), 80); impair::shift(x, 5400, kRate); impair::echo(x, 3, -6, 2.0); impair::clip8(x, 2.0);
        check("FM combined: +5.4 kHz, +80 ppm, echo, 8 bit", 0, x, 5400);
    });
    jobs.add([=] {
        auto x = impair::clock(clean(1, amSecs), 80); impair::shift(x, 400, kRate); impair::echo(x, 3, -10, 2.0); impair::clip8(x, 2.0);
        check("AM combined: +400 Hz, +80 ppm, echo, 8 bit", 1, x, 400);
    });
    jobs.run();
    if (fails) { printf("%d check(s) failed\n", fails.load()); return 1; }
    printf("OK\n");
    return 0;
}
