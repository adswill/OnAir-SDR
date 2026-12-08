// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Elektro-L GGAK, a phase-modulated downlink (residual carrier, split-phase bits) with no error correction: frames through tuning
// errors, drift, a clock error and a radio's spike at 0 Hz, and noise alone giving none.
// ONAIR_GGAK_BENCH=1 prints the frames recovered at each carrier-to-noise density.
#include "dect2/elektro/elektro_ggak.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <vector>

using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

struct Case { double rate = 240e3, cn0 = 60, cfo = 0, drift = 0, ppm = 0, index = 1.1, spur = 0, seconds = 30; };
struct Result { int good = 0, sent = 0; uint64_t bad = 0; double cfo = 0; };

static Result run(const Case& k) {
    GgakGenConfig g;
    g.rate = k.rate;
    g.snrDb = k.cn0 - 10 * std::log10(k.rate);
    g.cfoHz = k.cfo; g.driftHzPerS = k.drift; g.sroPpm = k.ppm; g.modIndex = k.index;
    GgakGenerator gen(g);
    GgakReceiver rx;
    rx.configure(k.rate);
    std::vector<cf32> buf(1 << 14);
    std::set<uint64_t> seen;
    GgakTelemetry t;
    uint64_t seq = 0;
    const size_t total = (size_t)(k.rate * k.seconds);
    Result r;
    for (size_t at = 0; at < total;) {
        const size_t n = std::min(buf.size(), total - at);
        gen.generate(buf.data(), n);
        if (k.spur > 0) for (size_t i = 0; i < n; i++) buf[i] += cf32((float)(k.spur * g.amplitude), 0.f);
        rx.feed(buf.data(), n);
        at += n;
        if (rx.telemetry(t, seq)) {
            seq = t.seq;
            for (const auto& f : t.frames) if (f.crcOk) seen.insert(f.timestamp);
            r.bad = t.blocksBad;
            r.cfo = t.cfoHz;
        }
    }
    r.good = (int)seen.size();
    r.sent = (int)(k.seconds * kGgakSymbolRate / (2.0 * kGgakFrameBits));
    return r;
}

int main() {
    if (std::getenv("ONAIR_GGAK_BENCH")) {
        for (double cn0 : {40.0, 42.0, 43.0, 44.0, 45.0, 46.0, 48.0, 50.0, 54.0, 60.0}) {
            Case a; a.cn0 = cn0; a.seconds = 60;
            Case b = a; b.cfo = 17000; b.drift = 15; b.ppm = 30; b.spur = 0.3;
            const Result x = run(a), y = run(b);
            printf("GGAK C/N0 %4.1f dBHz: clean %3d/%-3d (bad %3llu)   17 kHz off, 15 Hz/s, 30 ppm, DC spike %3d/%-3d (bad %3llu)\n", cn0, x.good, x.sent,
                   (unsigned long long)x.bad, y.good, y.sent, (unsigned long long)y.bad);
            fflush(stdout);
        }
        return 0;
    }
    auto show = [](const char* name, const Result& r) { printf("%-40s frames %3d/%-3d bad %llu cfo %.0f\n", name, r.good, r.sent, (unsigned long long)r.bad, r.cfo); fflush(stdout); };
    {
        Case k; const Result r = run(k); show("strong", r);
        CHECK(r.good >= r.sent - 6, "strong: %d of %d", r.good, r.sent);
    }
    {
        Case k; k.cn0 = 52; k.cfo = -23000; k.drift = -15; k.ppm = -40; k.spur = 0.3;
        const Result r = run(k); show("52 dBHz, off, drifting, DC spike", r);
        CHECK(r.good >= r.sent - 8, "off tune: %d of %d", r.good, r.sent);
        CHECK(std::fabs(r.cfo - (k.cfo + k.drift * k.seconds)) < 150, "off tune: cfo %.0f", r.cfo);
    }
    for (double index : {0.6, 1.35}) {
        Case k; k.cn0 = 55; k.index = index; k.cfo = 900;
        const Result r = run(k); show(index < 1 ? "small modulation index" : "large modulation index", r);
        CHECK(r.good >= r.sent - 8, "index %.2f: %d of %d", index, r.good, r.sent);
    }
    {
        Case k; k.rate = 1.024e6; k.cn0 = 52; k.cfo = 4000; k.ppm = 50;
        const Result r = run(k); show("1.024 Msps", r);
        CHECK(r.good >= r.sent - 8, "1.024 Msps: %d of %d", r.good, r.sent);
    }
    {
        Case k; k.cn0 = -100; k.seconds = 60; const Result r = run(k); show("noise only", r);
        CHECK(r.good == 0 && r.bad <= 1, "noise gave %d good and %llu bad frames", r.good, (unsigned long long)r.bad);
    }
    return fails ? 1 : 0;
}
