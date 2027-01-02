// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// The start of a wideband HF data signal (core/include/dect2/wbhf/wbhf_sync.h): bandwidth, waveform, interleaver, code and the place where the data begins,
// in noise, off frequency, with an echo, at any sample rate and block size, under a dial frequency; nothing from noise and a carrier; the cost.
// "noise <seconds>" on the command line: only noise, for that long; "echo <number>": only the two paths, so many times.
#include "dect2/dsp/gen_util.h"
#include "dect2/wbhf/wbhf_gen.h"
#include "dect2/wbhf/wbhf_sync.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::wbhf;
#include "../common/test_util.h"

namespace {

constexpr double kRate = 76800;
using Place = Front::Place;

struct Signal {
    std::vector<cf32> x;
    double data = 0;   // where the data begins, samples of x
};
// centreHz: of the signal in the capture; lead: silence before it
Signal make(const GenConfig& g, double rate, double centreHz, size_t lead, size_t tail) {
    const std::vector<uint8_t> msg(1, 0x55);
    Signal s;
    s.x = samples(g, msg, rate, centreHz);
    s.x.insert(s.x.begin(), lead, cf32());
    s.x.resize(s.x.size() + tail);
    s.data = (double)lead + ((double)preambleSymbols(g) + Modulator::kDelay) * rate / bandwidth(g.mode.kHz)->symbolRate;
    return s;
}
// White noise that gives `db` in the bandwidth of the waveform, for a signal of mean power 1
float sigma(int kHz, double rate, double db) { return (float)std::sqrt(std::pow(10, -db / 10) * rate / (1000.0 * kHz) / 2); }

struct Receiver {
    Front front;
    Watch watch;
    std::vector<cf32> y;
    bool configure(const Front::Config& c) {
        if (!front.configure(c)) return false;
        watch.configure(front.rate(), front.bands());
        return true;
    }
    void feed(const cf32* x, size_t n, std::vector<Found>& f) {
        y.clear();
        front.process(x, n, y);
        watch.feed(y.data(), y.size(), f);
    }
    std::vector<Found> run(const std::vector<cf32>& x, size_t block = 4096) {
        front.reset(); watch.reset();
        std::vector<Found> f;
        for (size_t i = 0; i < x.size(); i += block) feed(&x[i], std::min(block, x.size() - i), f);
        return f;
    }
};
bool same(const Mode& a, const Mode& b) { return a.kHz == b.kHz && a.wid == b.wid && a.len == b.len && a.k == b.k; }

// Every bandwidth in the automatic one, several waveforms, -6 dB and up to 75 Hz off
void weak() {
    Receiver r;
    CHECK(r.configure({kRate, Place::Centred, 0, 0}), "automatic bandwidth");
    CHECK(r.front.rate() == 76800 && r.front.bands().size() == 12, "%.0f samples/s, %zu bandwidths", r.front.rate(), r.front.bands().size());
    std::mt19937 rng(7);
    double worstPlace = 0, worstHz = 0;
    for (const auto& b : bandwidths()) {
        int all = 0, started = 0, parts = 0, wrong = 0;
        double db = 0, place = 0, hz2 = 0;
        std::vector<Mode> modes;
        for (int wid : {0, 1, 3, 5, 8, 10, 12, 13})
            for (int v = 0; v < 8; v++) if (const Mode m{b.kHz, wid, (Intl)(v >> 1), v & 1 ? 9 : 7}; interleaver(m.kHz, wid, m.len) && (v + wid) % 3 == 0) modes.push_back(m);
        for (int i = 0; i < 24; i++) {
            GenConfig g;
            g.mode = modes[(size_t)i % modes.size()];
            g.superFrames = 2;
            const double hz = i % 3 == 0 ? -75 : i % 3 == 1 ? 75 : (double)(rng() % 1500) / 10 - 75;
            Signal s = make(g, kRate, hz, 4000 + rng() % 4000, 6000);
            genutil::NoiseSource ns(rng());
            ns.add(s.x.data(), s.x.size(), sigma(b.kHz, kRate, -6));
            const auto f = r.run(s.x);
            all++;
            bool ok = false;
            for (const auto& x : f) {
                const double off = x.dataStart - s.data, chip = kRate / b.symbolRate;
                if (!same(x.mode, g.mode) || std::fabs(off) > 1.5 * chip || std::fabs(x.hz - hz) > 3) { wrong++; continue; }
                ok = true;
                if (x.shortFixed) continue;
                parts++;
                worstPlace = std::max(worstPlace, std::fabs(off) / chip); worstHz = std::max(worstHz, std::fabs(x.hz - hz));
                place += off / chip * off / chip; hz2 += (x.hz - hz) * (x.hz - hz); db += x.snrDb;
            }
            started += ok;
        }
        std::printf("%2d kHz at -6 dB: %d of %d started, %d of %d super-frames, %d wrong; error %.2f chips, %.2f Hz rms; SNR read %.1f dB\n", b.kHz, started, all, parts, 2 * all,
                    wrong, std::sqrt(place / parts), std::sqrt(hz2 / parts), db / parts);
        CHECK(started == all && !wrong, "%d kHz: %d of %d started, %d wrong", b.kHz, started, all, wrong);
        CHECK(parts >= 0.9 * 2 * all, "%d kHz: %d of %d super-frames", b.kHz, parts, 2 * all);
        CHECK(std::fabs(db / parts + 6) < 1.5, "%d kHz: SNR %.1f dB", b.kHz, db / parts);
    }
    std::printf("largest error: %.2f chips, %.2f Hz\n", worstPlace, worstHz);
}

// A strong signal: nothing beside the right answer, one line for each super-frame, the count running down; the short fixed section
void strong() {
    Receiver r;
    r.configure({kRate, Place::Centred, 0, 0});
    for (const auto& b : bandwidths()) for (const bool brief : {false, true}) {
        GenConfig g;
        g.mode = {b.kHz, 7, Intl::Medium, 9};
        g.superFrames = brief ? 1 : 4; g.shortFixed = brief; g.tlcBlocks = 2;
        Signal s = make(g, kRate, 20, 9000, 6000);
        genutil::NoiseSource ns((uint32_t)b.kHz);
        ns.add(s.x.data(), s.x.size(), sigma(b.kHz, kRate, brief ? 6 : 40));
        auto f = r.run(s.x);
        if (!brief) std::erase_if(f, [](const Found& l) { return l.shortFixed && l.count == 0 && l.update; });   // the last fixed symbol, a moment before the whole
        CHECK(f.size() == (size_t)g.superFrames, "%d kHz: %zu lines", b.kHz, f.size());
        for (size_t i = 0; i < f.size(); i++) {
            const double off = (f[i].dataStart - s.data) * b.symbolRate / kRate;
            CHECK(same(f[i].mode, g.mode) && f[i].count == g.superFrames - 1 - (int)i && f[i].update == (i > 0) && f[i].shortFixed == brief,
                  "%d kHz line %zu: %d kHz WID %d count %d", b.kHz, i, f[i].mode.kHz, f[i].mode.wid, f[i].count);
            CHECK(std::fabs(off) < (brief ? 0.2 : 0.05) && std::fabs(f[i].hz - 20) < (brief ? 1.5 : 0.2), "%d kHz: off by %.3f chips, %.2f Hz", b.kHz, off, f[i].hz - 20);
            CHECK(brief || f[i].snrDb > 20, "%d kHz: %.1f dB", b.kHz, (double)f[i].snrDb);
        }
    }
}

// Two equal paths, 2 ms apart
void echo(int tries) {
    Receiver r;
    r.configure({kRate, Place::Centred, 0, 0});
    const size_t late = (size_t)(0.002 * kRate);
    for (const auto& b : bandwidths()) for (const double db : {0.0, 20.0}) {
        int ok = 0;
        for (int i = 0; i < tries; i++) {
            GenConfig g;
            g.mode = {b.kHz, 2, Intl::Short, 7};
            g.superFrames = 2;
            Signal s = make(g, kRate, -33, 5000, 6000);
            const cf32 turn = std::polar(std::sqrt(0.5f), 1.6f * (float)i);
            for (size_t k = s.x.size(); k-- > 0;) s.x[k] = s.x[k] * std::sqrt(0.5f) + (k >= late ? s.x[k - late] * turn : cf32());
            genutil::NoiseSource ns((uint32_t)(b.kHz + 100 * i + 1));
            ns.add(s.x.data(), s.x.size(), sigma(b.kHz, kRate, db));
            const auto f = r.run(s.x);
            bool right = !f.empty();
            const double chip = kRate / b.symbolRate;
            for (const auto& x : f) right &= same(x.mode, g.mode) && x.dataStart > s.data - 1.5 * chip && x.dataStart < s.data + (double)late + 1.5 * chip;
            ok += right;
        }
        CHECK(ok == tries, "%d kHz, two paths at %.0f dB: %d of %d", b.kHz, db, ok, tries);
    }
}

// The front end: input rates, a fixed bandwidth, a dial frequency with both sidebands, a place away from the centre
void rates() {
    struct Case { double rate; Place place; double offset; int fixed, kHz; };
    const Case cases[] = {{76800, Place::Centred, 0, 24, 24},        {96000, Place::Upper, -24300, 0, 48},     {96000, Place::Upper, -24300, 0, 3},
                          {192000, Place::Lower, 24300, 0, 12},      {250000, Place::Centred, 60000, 6, 6},    {48000, Place::Upper, 0, 0, 18},
                          {12000, Place::Upper, 0, 3, 3},            {384000, Place::Lower, -40000, 36, 36},   {2000000, Place::Upper, -700000, 0, 30},
                          {2000000, Place::Lower, 500000, 3, 3},     {768000, Place::Centred, 100000, 0, 42}};
    for (const auto& c : cases) {
        Receiver r;
        CHECK(r.configure({c.rate, c.place, c.offset, c.fixed}), "%.0f samples/s", c.rate);
        GenConfig g;
        g.mode = {c.kHz, 6, Intl::Long, 7};
        g.superFrames = 2;
        const bool lower = c.place == Place::Lower;
        const double sub = c.place == Place::Centred ? 0 : bandwidth(c.kHz)->subCarrierHz;
        Signal s = make(g, c.rate, (lower ? -c.offset : c.offset) + sub + 41, (size_t)(0.05 * c.rate), (size_t)(0.1 * c.rate));
        if (lower) for (auto& v : s.x) v = std::conj(v);
        genutil::NoiseSource ns(3);
        ns.add(s.x.data(), s.x.size(), sigma(c.kHz, c.rate, 0));
        const auto f = r.run(s.x);
        bool right = f.size() >= 1 && f.size() <= 3;
        for (const auto& x : f) right &= same(x.mode, g.mode) && std::fabs(x.hz - 41) < 2 && std::fabs(x.dataStart / r.front.rate() - s.data / c.rate) < 0.004;
        CHECK(right && f.back().count == 0, "%.0f samples/s, %d kHz: %zu lines, %.1f Hz, %.2f ms", c.rate, c.kHz, f.size(), f.empty() ? 0 : f[0].hz,
              f.empty() ? 0 : 1000 * (f[0].dataStart / r.front.rate() - s.data / c.rate));
    }
    Receiver r;
    CHECK(!r.configure({kRate, Place::Centred, 0, 5}) && !r.configure({8000, Place::Centred, 3000, 3}), "a signal that does not exist or does not fit");
    CHECK(r.configure({48000, Place::Centred, 0, 0}) && r.front.bands().size() == 11, "48000 samples/s: %zu bandwidths", r.front.bands().size());
}

void blocks() {
    for (const double rate : {76800.0, 250000.0}) {
        Receiver r;
        r.configure({rate, Place::Upper, -24300, 0});
        GenConfig g;
        g.mode = {9, 3, Intl::Short, 9};
        Signal s = make(g, rate, bandwidth(9)->subCarrierHz - 24300 + 12.5, 7777, 40000);
        genutil::NoiseSource ns(11);
        ns.add(s.x.data(), s.x.size(), sigma(9, rate, 3));
        s.x[100] = {NAN, 0}; s.x[200] = {0, INFINITY};
        const auto a = r.run(s.x, 65536);
        CHECK(a.size() == 3, "%.0f samples/s: %zu lines", rate, a.size());
        for (const size_t n : {1, 7, 64, 1000, 4096, 30011}) {
            const auto b = r.run(s.x, n);
            bool eq = a.size() == b.size();
            for (size_t i = 0; eq && i < a.size(); i++) eq = same(a[i].mode, b[i].mode) && a[i].dataStart == b[i].dataStart && a[i].hz == b[i].hz
                                                             && a[i].snrDb == b[i].snrDb && a[i].score == b[i].score && a[i].count == b[i].count;
            CHECK(eq, "%.0f samples/s: blocks of %zu give something else", rate, n);
        }
    }
}

void nothing(double secs, double rate) {
    Receiver r;
    r.configure({rate, Place::Upper, -24300, 0});
    genutil::NoiseSource ns(99);
    std::vector<cf32> x((size_t)rate);
    std::vector<Found> f;
    double cpu = 0;
    for (double at = 0; at < secs; at++) {
        std::fill(x.begin(), x.end(), cf32());
        ns.add(x.data(), x.size(), 0.1f);
        const clock_t t0 = clock();
        for (size_t i = 0; i < x.size(); i += 4096) r.feed(&x[i], std::min<size_t>(4096, x.size() - i), f);
        cpu += (double)(clock() - t0) / CLOCKS_PER_SEC;
    }
    std::printf("noise, %.0f s at %.0f samples/s: %zu preambles, %.4f CPU seconds per signal second with the front end\n", secs, rate, f.size(), cpu / secs);
    for (const auto& h : f) std::printf("  %d kHz WID %d count %d score %.1f single %d\n", h.mode.kHz, h.mode.wid, h.count, (double)h.score, h.shortFixed);
    CHECK(f.empty(), "%zu preambles in noise", f.size());
    for (const double hz : {-22500.0, 437.0, 9999.0}) {
        for (size_t i = 0; i < x.size(); i++) x[i] = genutil::fastPolar(std::remainder(2 * math::kPi * hz * (double)i / rate, 2 * math::kPi));
        const auto c = r.run(x);
        CHECK(c.empty(), "%zu preambles in a carrier", c.size());
    }
}

}   // namespace

int main(int argc, char** argv) {
    if (argc > 2 && !std::strcmp(argv[1], "noise")) {
        nothing(std::atof(argv[2]), kRate);
        return testSummary("wbhf_sync");
    }
    if (argc > 2 && !std::strcmp(argv[1], "echo")) {
        echo(std::atoi(argv[2]));
        return testSummary("wbhf_sync");
    }
    weak();
    strong();
    echo(4);
    rates();
    blocks();
    nothing(40, kRate);
    nothing(10, 192000);
    return testSummary("wbhf_sync");
}
