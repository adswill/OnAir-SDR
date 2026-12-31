// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The rest on noise of the wxsat links: noise goes by, a signal is received from its first frame whenever it starts, impulses and a steady
// carrier do not hide it, and the caller's block sizes change nothing.
#include "dect2/common/stable_random.h"
#include "dect2/wxsat/wxsat_gen.h"
#include "dect2/wxsat/wxsat_proto.h"
#include "dect2/wxsat/wxsat_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Link { int profile; double rate, secs, snr, cfo; int frames; };   // frames: the least a signal of `secs` gives

static std::vector<cf32> signalOf(const Link& k, uint32_t seed) {
    WxsatGenConfig g; g.profile = k.profile; g.rate = k.rate; g.snrDb = k.snr; g.cfoHz = k.cfo; g.clockPpm = 20; g.seed = seed;
    WxsatGenerator gen(g);
    std::vector<cf32> v((size_t)(k.secs * k.rate));
    gen.generate(v.data(), v.size());
    return v;
}
static std::vector<cf32> noiseOf(const Link& k, size_t n, uint32_t seed) {   // as strong as the noise in signalOf (amplitude 0.4)
    const double sigma = 0.4 / std::sqrt(2 * std::pow(10.0, k.snr / 10) * wxProfile(k.profile).symbolRate / k.rate);
    std::mt19937 rng(seed);
    dect2::normal_distribution<float> nd(0.f, (float)sigma);
    std::vector<cf32> v(n);
    for (auto& x : v) { const float a = nd(rng), b = nd(rng); x = cf32(a, b); }
    return v;
}
static WxsatTelemetry telOf(WxsatReceiver& rx) { rx.flush(); WxsatTelemetry t; rx.telemetry(t, 0); return t; }

int main() {
    const Link links[] = {{kWxMsgRaw, 6e6, 0.3, 4, 600e3, 100}, {kWxAws, 6e6, 0.3, 4, -600e3, 45}, {kWxMeteorHrpt, 6e6, 0.9, 4, 500e3, 50}, {kWxNoaaGac, 8e6, 0.3, 5, -1.5e6, 20},
                          {kWxNoaaHrpt, 6e6, 1.0, 5, -500e3, 4}};
    for (const Link& k : links) {
        const char* id = wxProfile(k.profile).id;
        // noise, the signal at two places between the looks, a fade, the signal again: whole and in odd blocks
        std::vector<cf32> v = noiseOf(k, (size_t)(0.8 * k.rate), 3);
        const size_t quiet = v.size();
        for (uint32_t part = 0; part < 2; part++) {
            const std::vector<cf32> s = signalOf(k, 5 + part), n = noiseOf(k, (size_t)(0.11 * k.rate) + 100003, 8 + part);
            v.insert(v.end(), s.begin(), s.end());
            v.insert(v.end(), n.begin(), n.end());
        }
        WxsatReceiver a(k.profile), b(k.profile);
        a.configure(k.rate); b.configure(k.rate);
        a.feed(v.data(), quiet);
        const double idle = (double)a.idleInputSamples() / (double)quiet;
        const uint64_t none = telOf(a).blocksOk;
        a.feed(&v[quiet], v.size() - quiet);
        std::mt19937 rng(4);
        for (size_t i = 0; i < quiet;) { const size_t n = std::min<size_t>(quiet - i, 1 + rng() % 9000); b.feed(&v[i], n); i += n; }
        b.flush();
        for (size_t i = quiet; i < v.size();) { const size_t n = std::min<size_t>(v.size() - i, 1 + rng() % 9000); b.feed(&v[i], n); i += n; }
        const WxsatTelemetry x = telOf(a), y = telOf(b);
        printf("  %s: %.0f %% of the noise let go by, %llu frames, cfo %.0f\n", id, 100 * idle, (unsigned long long)x.blocksOk, x.cfoHz);
        CHECK(idle > 0.8 && none == 0, "%s: %.2f of the noise let go by, %llu frames in it", id, idle, (unsigned long long)none);
        CHECK((int64_t)x.blocksOk >= 2 * k.frames, "%s after noise: %llu frames", id, (unsigned long long)x.blocksOk);
        CHECK(x.blocksOk == y.blocksOk && x.cfoHz == y.cfoHz && x.snrDb == y.snrDb && x.constellation == y.constellation && a.idleInputSamples() == b.idleInputSamples(),
              "%s block sizes: %llu and %llu frames, cfo %.3f and %.3f", id, (unsigned long long)x.blocksOk, (unsigned long long)y.blocksOk, x.cfoHz, y.cfoHz);
        // a retune and a reset in the middle of a rest: nothing of the old samples is left
        WxsatReceiver one(k.profile), fresh(k.profile);
        one.configure(k.rate); fresh.configure(k.rate);
        one.feed(v.data(), quiet / 3 + 77);
        one.reset();
        const std::vector<cf32> s = signalOf(k, 9);
        one.feed(s.data(), s.size()); fresh.feed(s.data(), s.size());
        const WxsatTelemetry p = telOf(one), q = telOf(fresh);
        CHECK((int64_t)q.blocksOk >= k.frames && p.blocksOk == q.blocksOk && p.cfoHz == q.cfoHz, "%s after a reset: %llu frames, a new receiver %llu", id, (unsigned long long)p.blocksOk, (unsigned long long)q.blocksOk);
    }
    // Impulses of 20 us, far over the signal, in every look, and a steady carrier: taking the carrier out of the look must not spread the
    // impulses over the signal. RDAS has the same look.
    for (const Link& k : {Link{kWxAws, 6e6, 0.4, 5, 40e3, 10}, Link{kWxElektroRdas, 45e6, 0.06, 6, 150e3, 20}}) {
        const char* id = wxProfile(k.profile).id;
        std::vector<cf32> v = noiseOf(k, (size_t)((k.rate > 2e7 ? 0.05 : 0.3) * k.rate), 3);
        const size_t quiet = v.size();
        const std::vector<cf32> s = signalOf(k, 5);
        v.insert(v.end(), s.begin(), s.end());
        std::mt19937 rng(6);
        dect2::normal_distribution<float> nd(0.f, k.rate > 2e7 ? 400.f : 90.f);
        const float carrier = k.rate > 2e7 ? 0.4f : 0.15f;
        const size_t every = 30000, len = k.rate > 2e7 ? 200 : 120;
        for (size_t i = 0; i < v.size(); i++) {
            const double w = 0.7 * (double)i;
            v[i] += cf32(carrier * (float)std::cos(w), carrier * (float)std::sin(w));
            if (i % every < len) { const float a = nd(rng), b = nd(rng); v[i] += cf32(a, b); }
        }
        WxsatReceiver rx(k.profile); rx.configure(k.rate);
        rx.feed(v.data(), quiet);
        const uint64_t idle = rx.idleInputSamples();
        rx.feed(&v[quiet], s.size());
        const uint64_t slept = rx.idleInputSamples() - idle, ok = telOf(rx).blocksOk;
        // the impulses cost frames, more or fewer with every pattern and rounding (63 to 118 of 203 with RDAS): the measure is a receiver that
        // starts with the signal and has nothing to wake from
        WxsatReceiver direct(k.profile); direct.configure(k.rate);
        direct.feed(&v[quiet], s.size());
        const uint64_t least = std::max<uint64_t>((uint64_t)k.frames, telOf(direct).blocksOk / 2);
        printf("  %s with impulses and a steady carrier: %.2f of the noise and %.2f of the signal let go by, %llu frames\n", id, (double)idle / (double)quiet, (double)slept / (double)s.size(), (unsigned long long)ok);
        CHECK((double)idle > 0.6 * (double)quiet, "%s impulses: %.2f of the noise let go by", id, (double)idle / (double)quiet);
        CHECK((double)slept < 0.4 * (double)s.size() && ok >= least, "%s impulses: %.2f of the signal let go by, %llu frames, at least %llu", id, (double)slept / (double)s.size(), (unsigned long long)ok, (unsigned long long)least);
    }
    {   // broken samples in a rest
        const Link k{kWxMsgRaw, 6e6, 0.2, 6, 9e3, 60};
        std::vector<cf32> v = noiseOf(k, 1500000, 3);
        for (size_t i = 1000; i < v.size(); i += 5003) v[i] = i % 3 == 0 ? cf32(NAN, 0) : i % 3 == 1 ? cf32(0, INFINITY) : cf32(1e30f, -1e9f);
        const std::vector<cf32> s = signalOf(k, 5);
        v.insert(v.end(), s.begin(), s.end());
        WxsatReceiver rx(k.profile); rx.configure(k.rate);
        rx.feed(v.data(), v.size());
        const WxsatTelemetry t = telOf(rx);
        CHECK((int64_t)t.blocksOk >= k.frames && std::isfinite(t.cfoHz) && std::isfinite(t.snrDb), "broken samples: %llu frames", (unsigned long long)t.blocksOk);
    }
    if (fails) { printf("%d failures\n", fails); return 1; }
    printf("ok\n");
    return 0;
}
