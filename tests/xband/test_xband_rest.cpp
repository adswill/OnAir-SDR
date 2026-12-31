// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The satellite downlink receiver rests while there is only noise, and a weak signal that begins later is still received. Simulated only.
#include "dect2/common/stable_random.h"
#include "dect2/xband/xband_gen.h"
#include "dect2/xband/xband_rx.h"
#include "dect2/xband/xband_tel.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

// Noise from a pool, read from a random place each time. shape: 0 white, towards 1 a hump around the centre (a radio's own filter).
struct Noise {
    std::vector<cf32> pool;
    std::mt19937 rng{5};
    Noise(float sigma, float shape) : pool(1 << 21) {
        dect2::normal_distribution<float> nd(0.f, sigma);
        cf32 y(0, 0);
        for (auto& v : pool) { y = shape * y + cf32(nd(rng), nd(rng)); v = y; }
    }
    void feed(XbandReceiver& rx, double samples) {
        const size_t n = 1 << 16;
        for (double done = 0; done < samples; done += (double)n) rx.feed(&pool[rng() % (pool.size() - n)], n);
    }
};
static XbTelemetry last(XbandReceiver& rx) { rx.finish(); XbTelemetry t; rx.telemetry(t, 0); return t; }
// the noise of the generator: what the signal is added to, so that only the signal is new
static float sigmaFor(const XbandGenConfig& g) { return (float)std::sqrt(g.amp * g.amp / (std::pow(10.0, g.snrDb / 10) * xbLink(g.profile).symbolRate) * g.rate / 2); }

// 20 s of noise, then a weak signal for a second: its frames come, and at most a second of it is lost
static void lateSignal(int p, double snr, uint64_t minOk) {
    XbandGenConfig g; g.profile = p; g.rate = xbLink(p).sampleRate; g.snrDb = snr; g.cfoHz = 9000; g.clockPpm = 10; g.seed = 3;
    XbandReceiver rx(p); rx.configure(g.rate);
    Noise(sigmaFor(g), 0).feed(rx, 20 * g.rate);
    XbTelemetry t = last(rx);
    const double rest = (double)t.idleSkipped / (20 * g.rate);
    CHECK(t.blocksOk == 0 && rest > 0.8, "%s: %llu frames, %.0f %% rested on noise", xbLink(p).id, (unsigned long long)t.blocksOk, 100 * rest);
    XbandGenerator gen(g);
    std::vector<cf32> b(1 << 16);
    for (double done = 0; done < 1.5 * g.rate; done += (double)b.size()) { gen.generate(b.data(), b.size()); rx.feed(b.data(), b.size()); }
    t = last(rx);
    printf("  %-12s %2.0f dB after 20 s of noise: %.0f %% rested, %llu frames\n", xbLink(p).id, snr, 100 * rest, (unsigned long long)t.blocksOk);
    CHECK(t.blocksOk >= minOk, "%s: %llu frames after the noise", xbLink(p).id, (unsigned long long)t.blocksOk);
}

// The signal goes behind a hill and comes back while the transmitter runs on: the loops wander on the noise between, up to hundreds of kHz a second,
// and the receiver has to find the signal again.
static void dropout(int p, double sec, double gap) {
    XbandGenConfig g; g.profile = p; g.rate = xbLink(p).sampleRate; g.snrDb = 12; g.cfoHz = 21000; g.seed = 3;
    XbandGenerator gen(g); XbandReceiver rx(p); rx.configure(g.rate);
    Noise nz(sigmaFor(g), 0);
    std::vector<cf32> b(1 << 16);
    uint64_t ok[3];
    for (int part = 0; part < 3; part++) {
        for (double done = 0; done < (part == 1 ? gap : sec) * g.rate; done += (double)b.size()) {
            gen.generate(b.data(), b.size());
            if (part == 1) nz.feed(rx, (double)b.size()); else rx.feed(b.data(), b.size());
        }
        ok[part] = last(rx).blocksOk;
    }
    const uint64_t before = ok[0], after = ok[2] - ok[1];
    printf("  %-12s %llu frames, a gap of %.1f s, %llu frames\n", xbLink(p).id, (unsigned long long)before, gap, (unsigned long long)after);
    CHECK(before > 20 && after * 10 >= before * 8, "%s: %llu frames, after a gap of %.1f s %llu", xbLink(p).id, (unsigned long long)before, gap, (unsigned long long)after);
}

int main() {
    dropout(kXbNpp, 0.5, 1.2);
    dropout(kXbNpp, 0.5, 3);
    dropout(kXbJpss2, 0.3, 1.2);
    dropout(kXbLandsatS, 4, 3);
    dropout(kXbKanopus, 0.2, 1);
    lateSignal(kXbSaralL, 4, 15);
    lateSignal(kXbOceansat3, 4, 40);
    lateSignal(kXbLandsatS, 4, 20);

    // noise that a filter has shaped is still noise: the whole chain runs on less than a tenth of the fast links
    {
        Noise n(0.2f, 0.7f);
        for (int p : {kXbAquaAura, kXbLandsatX, kXbGcomC1, kXbMetopSg}) {
            const double total = 0.4 * xbLink(p).sampleRate;
            XbandReceiver rx(p); rx.configure(xbLink(p).sampleRate);
            n.feed(rx, total);
            const XbTelemetry t = last(rx);
            const double used = 1 - (double)t.idleSkipped / total;
            printf("  %-12s shaped noise: %.1f %% of the samples used, state %d\n", xbLink(p).id, 100 * used, t.state);
            CHECK(used < 0.2 && t.state == 0, "%s: %.0f %% of the noise went through", xbLink(p).id, 100 * used);
        }
    }

    // a fade within 20 s of the last frame is no reason to rest; after that the receiver rests again. In seconds of signal, not of the clock.
    {
        XbandGenConfig g; g.profile = kXbSaralL; g.rate = 3e6; g.snrDb = 8; g.cfoHz = -7000;
        XbandGenerator gen(g); XbandReceiver rx(g.profile); rx.configure(g.rate);
        Noise n(sigmaFor(g), 0);
        std::vector<cf32> b(1 << 16);
        for (int i = 0; i < 30; i++) { gen.generate(b.data(), b.size()); rx.feed(b.data(), b.size()); }
        const XbTelemetry a = last(rx);
        n.feed(rx, 15 * g.rate);
        const XbTelemetry c = last(rx);
        // Noise looks like a carrier every few minutes, and such a wake lasts 8 s: long enough here that one or two do not decide
        n.feed(rx, 90 * g.rate);
        XbTelemetry d = last(rx);
        const double after = (double)(d.idleSkipped - c.idleSkipped) / (90 * g.rate);
        if (d.state != 0) { n.feed(rx, 10 * g.rate); d = last(rx); }
        printf("  fade: %llu frames, %llu samples skipped in 15 s, then %.0f %% rested\n", (unsigned long long)a.blocksOk, (unsigned long long)(c.idleSkipped - a.idleSkipped), 100 * after);
        CHECK(a.blocksOk > 5, "frames before the fade: %llu", (unsigned long long)a.blocksOk);
        CHECK(c.idleSkipped == a.idleSkipped, "rested during a fade");
        CHECK(after > 0.6 && d.state == 0, "%.0f %% rested after the signal went, state %d", 100 * after, d.state);
    }
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
