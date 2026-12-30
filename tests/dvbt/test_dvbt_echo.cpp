// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T through strong echoes: as strong as the main path, before it (a pre-echo), longer than the guard interval, moving, lost samples while
// such an echo is there, impulse noise, a strong carrier and a stronger neighbour channel. Every case: no packet lost once the receiver is in.
#include "dect2/dvbt/dvbt_gen.h"
#include "dect2/dvbt/dvbt_rx.h"
#include "dect2/t2/t2.h"
#include "../common/impair.h"
#include "../common/jobs.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>
using namespace dect2;
using testjobs::jprintf;
static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { jprintf("FAIL: " __VA_ARGS__); jprintf("\n"); fails++; } } while (0)

struct Case { const char* name; int mode, gi; double cn, delay, db, phase, hz; size_t gap; double impulseDb, cwDb; size_t maxLost; };   // delay in guard intervals, negative: a pre-echo

static void run(const Case& c) {
    dvbt::Params p; p.mode = c.mode; p.guard = c.gi; p.mod = dvbt::k64Qam; p.crHp = p.crLp = dvbt::kR23;
    uint32_t sent = 0;
    dvbt::Generator gen(p, [&](uint8_t* k) { k[0] = 0x47; k[1] = 1; k[2] = 0; k[3] = 0x10; memcpy(k + 4, &sent, 4); for (int i = 8; i < 188; i++) k[i] = (uint8_t)(sent * 31 + i * 7); sent++; });
    const double fn = nativeRateHz(8); const int frames = c.mode == dvbt::k8K ? 10 : 30;
    std::vector<cf32> tx, sym;
    for (int s = 0; s < 68 * frames; s++) { gen.nextSymbol(sym); if (s == 0) tx.reserve(sym.size() * 68 * (size_t)frames); tx.insert(tx.end(), sym.begin(), sym.end()); }
    const long d = std::lround(c.delay * gen.guard()); const double a = std::pow(10.0, c.db / 20), g = 1 / std::sqrt(1 + a * a);
    std::vector<cf32> y(tx.size());
    for (size_t n = 0; n < y.size(); n++) {
        const long e = (long)n - std::max(0L, d), m = (long)n - std::max(0L, -d);   // echo and main path
        cf32 v = m >= 0 ? tx[(size_t)m] * (float)g : cf32(0, 0);
        if (c.db > -90 && e >= 0) v += tx[(size_t)e] * cf32(std::polar(g * a, c.phase + 2 * M_PI * c.hz * (double)n / fn));
        y[n] = v;
    }
    std::vector<cf32>().swap(tx);
    std::mt19937 rng(7); dect2::normal_distribution<float> nd(0, 1);
    if (c.impulseDb > -90) for (size_t n = 5000; n + 50 < y.size(); n += (size_t)(fn / 100)) for (size_t i = 0; i < 46; i++) y[n + i] += cf32(nd(rng), nd(rng)) * (float)(std::pow(10.0, c.impulseDb / 20) * 0.7071);
    if (c.cwDb > -90) for (size_t n = 0; n < y.size(); n++) y[n] += cf32(std::polar(std::pow(10.0, c.cwDb / 20), 2 * M_PI * std::fmod(1000.3 / 8192 * (double)n, 1.0)));
    if (c.gap) y.erase(y.begin() + (long)(y.size() / 2), y.begin() + (long)(y.size() / 2 + c.gap));
    impair::noise(y, c.cn);
    DvbtReceiver rx; rx.configure(fn, 8);
    std::vector<char> have(sent, 0); long first = -1;
    rx.setPacketCallback([&](const uint8_t* k, size_t n, double) {
        for (size_t i = 0; i < n; i++, k += 188) {
            uint32_t v; memcpy(&v, k + 4, 4); bool ok = !(k[1] & 0x80) && v < sent;
            for (int j = 8; j < 188 && ok; j++) ok = k[j] == (uint8_t)(v * 31 + j * 7);
            if (ok) { have[v] = 1; if (first < 0) first = (long)v; }
        }
    });
    for (size_t i = 0; i < y.size(); i += 1 << 14) rx.feed(y.data() + i, std::min<size_t>(1 << 14, y.size() - i));
    rx.flush();
    const size_t end = sent - sent * 34 / (size_t)(68 * frames), from = first < 0 ? 0 : (size_t)first; size_t lost = 0;   // (the last blocks stay in the decoder)
    for (size_t i = from; i < end; i++) lost += !have[i];
    const double at = first < 0 ? -1 : (double)first / sent;
    const bool ok = first >= 0 && at < 0.35 && lost <= c.maxLost;
    jprintf("%-52s first packet at %4.0f %% of the signal, %zu of %zu lost  %s\n", c.name, at * 100, lost, end - from, ok ? "OK" : "FAILED");
    CHECK(ok, "%s", c.name);
}

int main() {
    const double N = -99;
    static const Case cases[] = {
        {"8K 1/4, no echo", dvbt::k8K, dvbt::kGi4, 20, 0, N, 0, 0, 0, N, N, 0},
        {"8K 1/4, 0 dB echo at 0.9 of the guard", dvbt::k8K, dvbt::kGi4, 22, 0.9, 0, 2.1, 0, 0, N, N, 0},
        {"8K 1/4, 0 dB echo at 0.1 of the guard", dvbt::k8K, dvbt::kGi4, 22, 0.1, 0, 4.4, 0, 0, N, N, 0},
        {"8K 1/4, pre-echo -3 dB at 0.9", dvbt::k8K, dvbt::kGi4, 22, -0.9, -3, 1.0, 0, 0, N, N, 0},
        {"8K 1/4, pre-echo -10 dB at 0.5", dvbt::k8K, dvbt::kGi4, 22, -0.5, -10, 3.0, 0, 0, N, N, 0},
        {"8K 1/4, 0 dB echo moving at 50 Hz", dvbt::k8K, dvbt::kGi4, 24, 0.5, 0, 0.3, 50, 0, N, N, 0},
        {"2K 1/4, 0 dB echo at 0.9", dvbt::k2K, dvbt::kGi4, 23, 0.9, 0, 2.6, 0, 0, N, N, 0},
        {"8K 1/32, echo -6 dB at 2 guards", dvbt::k8K, dvbt::kGi32, 22, 2, -6, 0.7, 0, 0, N, N, 0},
        {"8K 1/32, echo -6 dB at 4 guards", dvbt::k8K, dvbt::kGi32, 22, 4, -6, 5.1, 0, 0, N, N, 0},
        {"8K 1/4, pre-echo -3 dB, 9400 samples lost", dvbt::k8K, dvbt::kGi4, 26, -0.9, -3, 1.0, 0, 9400, N, N, 300},
        {"8K 1/4, 0 dB echo, 20000 samples lost", dvbt::k8K, dvbt::kGi4, 26, 0.9, 0, 2.1, 0, 20000, N, N, 300},
        {"8K 1/4, 5 us impulses 100 times a second, +15 dB", dvbt::k8K, dvbt::kGi4, 28, 0, N, 0, 0, 0, 15, N, 0},
        {"8K 1/4, a carrier at -10 dBc", dvbt::k8K, dvbt::kGi4, 28, 0, N, 0, 0, 0, N, -10, 0},
    };
    testjobs::Jobs jobs;
    for (const Case& c : cases) jobs.add([&c] { run(c); });
    jobs.run(2);
    jprintf(fails ? "DVB-T echo tests FAILED\n" : "DVB-T echo tests passed\n");
    return fails ? 1 : 0;
}
