// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DVB-T receiver rests on noise (core/src/dvbt/dvbt_look.h): white noise, noise with a slope and noise with a steady carrier cost a small
// part of what the search for a signal in them costs, and a signal that begins, or comes back, at any moment of the rest is received from its first samples on.
#include "dect2/common/stable_random.h"
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/dvbt/dvbt_rx.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/t2/t2.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static const double kRate = nativeRateHz(8);
static std::vector<cf32> gNoise;   // a second of noise of power 1

static uint32_t gSent = 0;
static std::vector<cf32> makeSignal(int mode, int guard, double secs) {
    dvbt::Params p; p.mode = mode; p.guard = guard; p.mod = dvbt::k16Qam; p.crHp = p.crLp = dvbt::kR23;
    gSent = 0;
    dvbt::Generator gen(p, [&](uint8_t* k) { k[0] = 0x47; k[1] = 1; k[2] = 0; k[3] = 0x10; memcpy(k + 4, &gSent, 4); for (int i = 8; i < 188; i++) k[i] = (uint8_t)(gSent * 31 + (uint32_t)i * 7); gSent++; });
    std::vector<cf32> x, sym;
    while (x.size() < (size_t)(secs * kRate)) { gen.nextSymbol(sym); x.insert(x.end(), sym.begin(), sym.end()); }
    return x;
}

// another service: OFDM with the prefix of 2K 1/32, no pilots and no TPS
static std::vector<cf32> makeForeign(double secs) {
    std::mt19937 r(5); Fft f(2048);
    std::vector<cf32> x, b(2048);
    while (x.size() < (size_t)(secs * kRate)) {
        std::fill(b.begin(), b.end(), cf32(0, 0));
        for (int k = 0; k < 1705; k++) { const float re = (r() & 1) ? 1.f : -1.f, im = (r() & 1) ? 1.f : -1.f; b[(size_t)((k - 852 + 2048) % 2048)] = cf32(re, im) * 0.0171f; }
        f.forward(b.data());
        x.insert(x.end(), b.end() - 64, b.end()); x.insert(x.end(), b.begin(), b.end());
    }
    x.resize((size_t)(secs * kRate));
    return x;
}

// impulses of 5 us every 9 ms (in nearly every look), db over a signal of power 1 (every one different noise)
static void addImpulses(std::vector<cf32>& x, double db) {
    std::mt19937 r(11); dect2::normal_distribution<float> nd(0, 1);
    const float g = (float)(std::pow(10, db / 20) * 0.70710678);
    for (size_t i = 5000; i + 46 < x.size(); i += (size_t)(0.009 * kRate)) for (size_t k = 0; k < 46; k++) { const float a = nd(r), b = nd(r); x[i + k] += cf32(a, b) * g; }
}

struct Feeder {
    DvbtReceiver rx;
    size_t good = 0, bad = 0, pos = 0;
    uint32_t firstPacket = 0;
    double firstAt = -1;   // seconds of input at the first good packet
    explicit Feeder(double rate = kRate) {
        rx.configure(rate, 8);
        rx.setComputeMode(0);
        rx.setPacketCallback([this](const uint8_t* k, size_t n, double) {
            for (size_t i = 0; i < n; i++, k += 188) {
                uint32_t v; memcpy(&v, k + 4, 4);
                bool ok = !(k[1] & 0x80);
                for (int j = 8; j < 188 && ok; j++) ok = k[j] == (uint8_t)(v * 31 + (uint32_t)j * 7);
                if (!ok) { bad++; continue; }
                if (firstAt < 0) { firstAt = (double)pos / kRate; firstPacket = v; }
                good++;
            }
        });
    }
    // sig (may be empty: noise only) under noise at -14 dB, or noise alone at its own power
    void feed(const std::vector<cf32>* sig, double secs, size_t block, bool notFinite = false) {
        const size_t n = sig ? sig->size() : (size_t)(secs * kRate);
        std::vector<cf32> b;
        for (size_t i = 0; i < n; i += block) {
            const size_t k = std::min(block, n - i);
            b.resize(k);
            for (size_t q = 0; q < k; q++) b[q] = gNoise[(pos + q) % gNoise.size()] * 0.2f;
            if (sig) for (size_t q = 0; q < k; q++) b[q] += (*sig)[i + q];
            if (notFinite && (i / block) % 50 == 7) b[k / 2] = cf32(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
            pos += k;
            rx.feed(b.data(), k);
        }
    }
};

static double cpuPerSecond(DvbtReceiver& rx, const std::vector<cf32>& x, int loops) {
    const double t = processCpuSecs();
    for (int l = 0; l < loops; l++) for (size_t i = 0; i < x.size(); i += 16384) rx.feed(x.data() + i, std::min<size_t>(16384, x.size() - i));
    return (processCpuSecs() - t) / ((double)x.size() / kRate * loops);
}

int main() {
    std::mt19937 rng(3); dect2::normal_distribution<float> nd(0, 1);
    gNoise.resize((size_t)kRate);
    for (cf32& v : gNoise) { const float a = nd(rng), b = nd(rng); v = cf32(a, b) * 0.70710678f; }

    // ---- what noise costs at rest, against the same receiver awake on the same noise: for a quarter of a second after configure() it searches
    // all of it, as it did all the time before it could rest. (Not against a signal: that gets cheaper with every improvement of its reception.)
    {
        std::vector<cf32> sloped(gNoise.size()), carrier(gNoise.size());
        cf32 z = 0;
        for (size_t i = 0; i < gNoise.size(); i++) { z = 0.9f * z + gNoise[i]; sloped[i] = z; carrier[i] = gNoise[i] + cf32(std::polar(3.0, 2 * M_PI * std::fmod(131000.0 / kRate * (double)i, 1.0))); }
        const struct { const char* name; const std::vector<cf32>* x; } kinds[] = {{"white noise", &gNoise}, {"sloped noise", &sloped}, {"a carrier in noise", &carrier}};
        for (const auto& k : kinds) {
            DvbtReceiver r; r.setComputeMode(0);
            const std::vector<cf32> start(k.x->begin(), k.x->begin() + (std::ptrdiff_t)(0.24 * kRate));
            double awake = 0; for (int i = 0; i < 12; i++) { r.configure(kRate, 8); awake += cpuPerSecond(r, start, 1) / 12; }
            r.configure(kRate, 8);
            const double c = cpuPerSecond(r, *k.x, 20);
            RxTelemetry t; const bool got = r.telemetry(t, 0);
            const uint64_t s0 = t.seq;
            r.feed(gNoise.data(), 16384);
            printf("%-20s %.3f of the search's processor time\n", k.name, c / awake);
            CHECK(c < 0.35 * awake, "%s costs %.3f of the search", k.name, c / awake);   // 0.10 to 0.13; without the rest 0.75 to 1
            CHECK(got && t.state == 0 && r.detectLevel() == 0, "%s: state %d, detect level %d", k.name, t.state, r.detectLevel());
            CHECK(r.telemetry(t, s0) && t.seq > s0, "%s: the telemetry stands still at rest", k.name);
        }
    }

    // ---- impulses of 50 us in a weak signal: the timing window followed a peak to and fro at the same symbol, a hundred thousand times over
    // (0.4 s of signal took 17 s and 118 s of processor time in these two)
    {
        const std::vector<cf32> sig = makeSignal(dvbt::k2K, dvbt::kGi8, 0.4);
        for (unsigned seed : {108u, 287u}) {
            std::vector<cf32> x = sig;
            std::mt19937 r(seed); dect2::normal_distribution<float> n(0, 1);
            for (size_t i = 2000 + r() % 90000; i + 457 < x.size(); i += 30000 + r() % 90000) for (size_t k = 0; k < 457; k++) { const float a = n(r), b = n(r); x[i + k] += cf32(a, b) * 70.710678f; }
            for (cf32& v : x) { const float a = n(r), b = n(r); v += cf32(a, b) * 0.11f; }
            Feeder f; const double t = processCpuSecs(); f.feed(&x, 0, 16384); f.rx.flush(); const double c = processCpuSecs() - t;
            printf("impulses in a weak signal, %u: %.2f s of processor time, %zu good\n", seed, c, f.good);
            CHECK(c < 5, "%.1f s of processor time for 0.4 s of signal", c);
        }
    }

    // ---- a signal after a rest: as many packets as without the noise before it, and the first one as early
    for (int m = 0; m < 2; m++) {
        const std::vector<cf32> sig = makeSignal(m ? dvbt::k8K : dvbt::k2K, m ? dvbt::kGi4 : dvbt::kGi32, m ? 0.6 : 0.3);
        Feeder ref; ref.feed(nullptr, 0.02, 16384); ref.feed(&sig, 0, 16384); ref.rx.flush();
        CHECK(ref.good > 500 && ref.bad == 0, "without a rest: %zu good, %zu bad", ref.good, ref.bad);
        const double refAt = ref.firstAt - 0.02;
        const size_t blocks[] = {777, 16384, 65536, 1000000};
        for (int i = 0; i < 4; i++) {
            const double lead = 1.0 + 0.0217 * i;
            Feeder f; f.feed(nullptr, lead, 16384); f.feed(&sig, 0, blocks[i], i == 1); f.rx.flush();
            printf("%s after %.3f s of noise, blocks of %7zu: %zu good, %zu bad (without: %zu), first packet at %.3f s (%.3f)\n", m ? "8K 1/4 " : "2K 1/32", lead, blocks[i], f.good, f.bad, ref.good, f.firstAt - lead, refAt);
            CHECK(f.good + 40 >= ref.good && (i == 1 || f.bad == 0), "%zu good, %zu bad after a rest, %zu without", f.good, f.bad, ref.good);
            CHECK(f.firstAt - lead < refAt + 0.12 + (double)blocks[i] / kRate, "first packet %.3f s after the start, %.3f without a rest", f.firstAt - lead, refAt);
        }
        // impulses in the noise and in the signal: most of the power, in less than a thousandth of the time
        for (double db : {45.0, 50.0}) {
            std::vector<cf32> lead((size_t)(1.0 * kRate)), hit = sig; addImpulses(lead, db); addImpulses(hit, db);
            Feeder a; a.feed(nullptr, 0.02, 16384); a.feed(&hit, 0, 16384); a.rx.flush();
            Feeder f; f.feed(&lead, 0, 16384);
            CHECK(f.rx.detectLevel() == 0, "impulses alone: detect level %d", f.rx.detectLevel());
            f.feed(&hit, 0, 16384); f.rx.flush();
            printf("%s with impulses of +%.0f dB: %zu good after a rest, %zu without\n", m ? "8K 1/4 " : "2K 1/32", db, f.good, a.good);
            // which TPS block is the first with few enough impulses in it depends on where the search began: up to half of these short signals
            CHECK(a.good > 500 && 2 * f.good >= a.good, "impulses of +%.0f dB: %zu good after a rest, %zu without", db, f.good, a.good);
        }
        // the signal ends (a long fade), comes back; then another channel: nothing of the one before is reported
        Feeder f; f.feed(&sig, 0, 16384); const size_t one = f.good; f.feed(nullptr, 7.5, 16384); f.good = f.bad = 0;
        const double back = (double)f.pos / kRate; f.firstAt = -1;
        f.feed(&sig, 0, 16384);
        printf("%s after a fade of 7.5 s: %zu good, the first %.3f s after its end\n", m ? "8K 1/4 " : "2K 1/32", f.good, f.firstAt - back);
        CHECK(one > 500 && f.good + 40 >= ref.good, "after a fade of 7.5 s: %zu good (%zu before it)", f.good, one);
        f.rx.configure(kRate, 8);
        RxTelemetry t; CHECK(!f.rx.telemetry(t, 0) || !t.dvbt.tpsOk, "the old channel is reported after configure()");
        f.good = 0; f.feed(nullptr, 0.7, 16384); f.rx.flush();
        CHECK(f.good == 0 && f.rx.detectLevel() == 0, "%zu packets, level %d of the channel before", f.good, f.rx.detectLevel());
        const double next = (double)f.pos / kRate; f.firstAt = -1;
        f.feed(&sig, 0, 16384); f.rx.flush();
        printf("%s on the next channel: %zu good, the first %.3f s after its start (without a rest %zu, %.3f s)\n", m ? "8K 1/4 " : "2K 1/32", f.good, f.firstAt - next, ref.good, refAt);
        CHECK(f.good + 40 >= ref.good, "on the next channel: %zu good", f.good);
    }
    // ---- a pulsed interferer (4 ms in every 46.5 ms, narrow, +10 dB): it damages most TPS frames, so some starts wait long for theirs; but none
    // may put its window by a look at the channel that a burst has spoilt, which then never received a packet
    {
        const std::vector<cf32> sig = makeSignal(dvbt::k8K, dvbt::kGi32, 1.6);
        size_t least = SIZE_MAX, sum = 0;
        for (int i = 0; i < 12; i++) {
            std::vector<cf32> x((size_t)(0.6 * kRate)); x.insert(x.end(), sig.begin(), sig.end());
            std::mt19937 r((uint32_t)(20 + i)); dect2::normal_distribution<float> bd(0, 1);
            const double a = std::exp(-M_PI * 200e3 / kRate), g = std::sqrt(10 * (1 - a * a) / 2), per = 0.0465;
            cf32 z = 0;
            for (size_t k = 0; k < x.size(); k++) {
                if (std::fmod((double)k / kRate + per * i / 12, per) >= 0.004) continue;
                const float u = bd(r), v = bd(r);
                z = (float)a * z + cf32(u, v);
                x[k] += z * cf32(std::polar(g, 2 * M_PI * std::fmod(3e6 / kRate * (double)k, 1.0)));
            }
            Feeder f; f.feed(&x, 0, 16384); f.rx.flush();
            printf("8K 1/32 with bursts, start %d: %zu good, the first %.3f s after the start\n", i, f.good, f.firstAt - 0.6);
            least = std::min(least, f.good); sum += f.good;
        }
        printf("8K 1/32 with bursts: %zu good, at least %zu\n", sum, least);
        CHECK(least > 1000, "8K 1/32 with bursts: a start with only %zu good packets", least);   // 2173; with the spoilt look 392 (start 3)
    }
    // ---- interference that hits every TPS frame for longer than a try, then stops: the pilots show that it is DVB-T, so no pause follows the try
    {
        std::vector<cf32> x((size_t)(0.6 * kRate)); const std::vector<cf32> sig = makeSignal(dvbt::k8K, dvbt::kGi32, 2.7);
        x.insert(x.end(), sig.begin(), sig.end());
        const double stop = 2.7;
        for (size_t k = 0; k < (size_t)(stop * kRate); k++) if (std::fmod((double)k / kRate, 0.04) < 0.008) x[k] += gNoise[(k * 7) % gNoise.size()] * 10.f;
        Feeder f; f.feed(&x, 0, 16384); f.rx.flush();
        printf("8K 1/32 after 2.1 s of strong bursts: %zu good, the first %.3f s after their end\n", f.good, f.firstAt - stop);
        CHECK(f.good > 500 && f.firstAt - stop < 0.25, "after strong bursts: %zu good, the first %.3f s after their end", f.good, f.firstAt - stop);
    }
    // ---- another service of the same mode and guard, tried and left alone, then DVB-T in its place: not more than half a second later than at once
    {
        const std::vector<cf32> sig = makeSignal(dvbt::k2K, dvbt::kGi32, 0.7);
        for (double until : {4.33, 5.71}) {
            const std::vector<cf32> other = makeForeign(until);
            Feeder f; f.feed(&other, 0, 16384);
            CHECK(f.good == 0, "%zu packets of a service that has none", f.good);
            f.feed(&sig, 0, 16384); f.rx.flush();
            printf("2K 1/32 after %.2f s of another service: first packet at %.3f s\n", until, f.firstAt - until);
            CHECK(f.firstAt > 0 && f.firstAt - until < 0.54, "after another service: %zu good, the first at %.3f s", f.good, f.firstAt - until);
        }
    }
    printf(fails ? "DVB-T rest tests FAILED\n" : "DVB-T rest tests passed\n");
    return fails ? 1 : 0;
}
