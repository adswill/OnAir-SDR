// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// New Packet Radio on a quiet channel (core/src/xlink/npr.cpp): the processor time on noise at 4 Msps, the first burst after silence and after noise at every
// symbol rate, impulses at rest and during traffic, a tuning offset, the same frames whatever the size of the blocks, samples that are not a number, reset.
//
// The processor time is a ratio, never seconds: the receiver against one RationalResampler (4 to 2 Msps, the filter of the fastest chain) over the same samples in
// the same run, in turns, the sum of all turns: Windows counts in steps of 15.6 ms.
#include "dect2/common/stable_random.h"
#include "dect2/dsp/resampler.h"
#include "dect2/xlink/npr.h"
#include "dect2/xlink/xlink_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::xlink::npr;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

static constexpr double kRadio = 4e6;

static std::vector<cf32> noise(size_t n, float sigma, uint32_t seed) {
    std::mt19937 e(seed);
    dect2::normal_distribution<float> d(0.f, sigma);
    std::vector<cf32> v(n);
    for (cf32& z : v) { const float a = d(e), b = d(e); z = cf32(a, b); }
    return v;
}

// A frame at 4 Msps, of amplitude 1: the generator's phase at 16 samples per symbol, read in between
static std::vector<cf32> frame(int rate, int net, uint32_t seed, double offsetHz = 0) {
    std::mt19937 g(seed);
    std::vector<uint8_t> bytes(24);
    for (uint8_t& b : bytes) b = (uint8_t)g();
    const std::vector<cf32> f = txFrame(rate, net, bytes, 16);
    std::vector<double> ph(f.size());
    for (size_t i = 1; i < f.size(); i++) ph[i] = ph[i - 1] + (double)std::arg(f[i] * std::conj(f[i - 1]));
    const double step = 16 * kSymbolRates[rate] / kRadio;
    std::vector<cf32> o;
    for (size_t k = 0;; k++) {
        const double t = (double)k * step;
        const size_t i = (size_t)t;
        if (i + 1 >= ph.size()) return o;
        const double p = ph[i] + (t - (double)i) * (ph[i + 1] - ph[i]) + 2 * 3.14159265358979 * offsetHz * (double)k / kRadio;
        o.push_back(cf32((float)std::cos(p), (float)std::sin(p)));
    }
}

static void put(std::vector<cf32>& s, size_t at, const std::vector<cf32>& f) { for (size_t i = 0; i < f.size() && at + i < s.size(); i++) s[at + i] += f[i]; }

static void start(XlinkReceiver& r, double tuneHz = 0) {
    r.setLogCallback([](const std::string&) {});
    r.setProtocols(xlink::Npr);
    r.setSignalOffset(tuneHz);
    r.configure(kRadio);
}
static void feed(XlinkReceiver& r, const std::vector<cf32>& v, size_t block) { for (size_t i = 0; i < v.size(); i += block) r.feed(v.data() + i, std::min(block, v.size() - i)); }

// what was received, sorted: symbol rate, network, frequency
static std::vector<std::string> heard(XlinkReceiver& r) {
    XlinkTelemetry t;
    r.telemetry(t, ~0ull);
    std::vector<std::string> o;
    for (const XlinkFrame& f : t.frames) { char b[96]; snprintf(b, sizeof b, "%s ksym/s %s %.0f", f.detail.substr(0, f.detail.find(' ')).c_str(), f.id.c_str(), f.freqHz / 100); o.push_back(b); }
    std::sort(o.begin(), o.end());
    return o;
}
static std::vector<std::string> receive(const std::vector<cf32>& v, size_t block, double tuneHz = 0) { XlinkReceiver r; start(r, tuneHz); feed(r, v, block); return heard(r); }
static int count(const std::vector<std::string>& h, int rate, int net) {
    char want[64]; snprintf(want, sizeof want, "%.0f ksym/s network %d ", kSymbolRates[rate] / 1e3, net);
    return (int)std::count_if(h.begin(), h.end(), [&](const std::string& s) { return s.rfind(want, 0) == 0; });
}

static void processorTime() {
    const std::vector<cf32> v = noise(1000000, 0.1f, 7);
    constexpr size_t kBlock = 16384;
    constexpr int kTurns = 8;
    double rx = 0, one = 0;
    size_t frames = 0;
    std::vector<cf32> out;
    for (int turn = 0; turn < kTurns; turn++) {
        RationalResampler rs;
        rs.allowFastX86(true);
        CHECK(rs.configure(kRadio, 2e6, nullptr, 650e3), "the resampler of the comparison");
        double t = threadCpuSecs();
        for (int k = 0; k < 4; k++) for (size_t i = 0; i < v.size(); i += kBlock) { out.clear(); rs.process(v.data() + i, std::min(kBlock, v.size() - i), out); }
        one += threadCpuSecs() - t;
        XlinkReceiver r;
        start(r);
        r.feed(v.data(), 1024);   // builds its chains
        t = threadCpuSecs();
        feed(r, v, kBlock);
        rx += 4 * (threadCpuSecs() - t);
        frames += heard(r).size();
    }
    printf("noise at 4 Msps: receiver %.4f, one resampler %.4f s of processor time per second: ratio %.1f\n", rx / kTurns, one / kTurns, rx / one);
    CHECK(rx < 25 * one, "the receiver takes %.1f times the processor time of one resampler on noise", rx / one);
    CHECK(frames == 0, "%d frames in noise", (int)frames);

    // the first look leaves few positions to the second
    std::mt19937 e(3);
    std::uniform_int_distribution<int> u(-3141, 3141);
    std::vector<float> d(200000);
    for (float& x : d) x = (float)u(e) / 1000.f;
    SyncFinder f(0);
    f.feed(d.data(), d.size());
    CHECK(f.looked() > 0 && f.looked() < (int64_t)d.size() / 20, "%lld of %d positions looked at on noise", (long long)f.looked(), (int)d.size());
}

// One burst long after the start, out of silence and out of noise, and a second one soon after it: each is received once at every rate and block size
static void bursts() {
    for (int rate = 0; rate < 5; rate++)
        for (float sigma : {0.f, 0.05f}) {
            const int net = 3 * rate + 1;
            std::vector<cf32> v = noise(3000000, sigma, (uint32_t)rate + 20);
            put(v, 2400123, frame(rate, net, 1, 0.2 * kSymbolRates[rate]));
            put(v, 2700456, frame(rate, net, 2, 0.2 * kSymbolRates[rate]));
            const std::vector<std::string> a = receive(v, 65536), b = receive(v, 777);
            CHECK(count(a, rate, net) == 2 && a.size() == 2, "rate %d noise %.2f: %d of 2 bursts, %d frames in all", rate, sigma, count(a, rate, net), (int)a.size());
            CHECK(a == b, "rate %d noise %.2f: other frames in blocks of 777", rate, sigma);
        }
}

// Impulses of 5 and 200 us every 10 ms, 20 and 60 dB over the signal, before the bursts and between them
static void impulses() {
    for (int rate : {0, 4})
        for (int len : {20, 800})
            for (float amp : {10.f, 1000.f}) {
                std::vector<cf32> v = noise(1200000, 0.05f, 31);
                for (size_t p = 20000; p < v.size(); p += 40000) for (size_t i = 0; i < (size_t)len; i++) v[p + i] += std::polar(amp, 0.7f * (float)(i * i % 97));
                for (size_t k = 0; k < 8; k++) put(v, 802000 + 40000 * k, frame(rate, 9, (uint32_t)k));   // clear of the impulses
                const std::vector<std::string> h = receive(v, 16384);
                CHECK(count(h, rate, 9) == 8, "rate %d impulses of %d samples, amplitude %.0f: %d of 8 bursts", rate, len, amp, count(h, rate, 9));
            }
}

static void offsetsAndBadSamples() {
    // through the tuning offset, in two block sizes
    std::vector<cf32> v = noise(300000, 0.05f, 41);
    put(v, 100000, frame(3, 6, 5, 700e3));
    const std::vector<std::string> a = receive(v, 65536, 700e3), b = receive(v, 101, 700e3);
    CHECK(count(a, 3, 6) == 1 && a == b, "tuned 700 kHz off: %d of 1", count(a, 3, 6));
    // not a number, infinity and huge values, then a frame
    v = noise(300000, 0.05f, 42);
    const float bad[4] = {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 3e38f, -1e30f};
    for (size_t i = 0; i < 4000; i++) v[50000 + i] = cf32(bad[i % 4], bad[(i / 4) % 4]);
    put(v, 60000, frame(2, 11, 6));
    for (double tune : {0.0, 1.0}) { const std::vector<std::string> h = receive(v, 4096, tune); CHECK(count(h, 2, 11) == 1, "after bad samples: %d of 1", count(h, 2, 11)); }
    // a reset in the middle of the sync word forgets the preamble
    const std::vector<cf32> f = frame(1, 2, 7);
    const size_t cut = 45 * 40;   // 45 symbols: past the preamble
    const std::vector<cf32> head(f.begin(), f.begin() + (std::ptrdiff_t)cut), tail(f.begin() + (std::ptrdiff_t)cut, f.end()), quiet(8000);
    for (bool reset : {false, true}) {
        XlinkReceiver r;
        start(r);
        feed(r, head, 4096);
        if (reset) r.reset();
        feed(r, tail, 4096);
        feed(r, quiet, 4096);
        CHECK(count(heard(r), 1, 2) == (reset ? 0 : 1), "reset %d: %d frames", (int)reset, count(heard(r), 1, 2));
    }
}

int main() {
    processorTime();
    bursts();
    impulses();
    offsetsAndBadSamples();
    return testSummary("npr idle");
}
