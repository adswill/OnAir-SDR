// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Marine VHF duplex channel 5 (ship 156.250 MHz, coast 160.850 MHz, #614): both sides are followed as one channel. The ship and the coast carrier are
// separate receivers, so each keeps its own squelch state and frequency: the row of the channel shows the frequency that is open now, the coast
// station's squelch is not closed by the idle ship carrier, and a coast call is logged on 160.850 MHz.
#include "dect2/marinevhf/marinevhf_rx.h"
#include "dect2/marinevhf/marinevhf_tel.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <thread>
using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static const double kFs = 6.0e6, kCenter = 158.55e6;
struct Tx { double mhz; double t0, t1; double toneHz; };

static std::vector<cf32> synth(const std::vector<Tx>& txs, float amp, float sigma, double dur) {
    const size_t n = (size_t)(dur * kFs);
    std::vector<cf32> x(n);
    std::mt19937 rng(11);
    std::normal_distribution<float> g(0.f, sigma);
    for (size_t i = 0; i < n; i++) x[i] = cf32(g(rng), g(rng));
    for (const Tx& t : txs) {
        const double off = t.mhz * 1e6 - kCenter;
        const size_t a = (size_t)(t.t0 * kFs), b = std::min(n, (size_t)(t.t1 * kFs));
        double phi = 0;
        for (size_t i = a; i < b; i++) {
            const double ts = (double)i / kFs;
            phi += 2 * M_PI * 3000.0 * (0.6 * std::sin(2 * M_PI * t.toneHz * ts) + 0.4 * std::sin(2 * M_PI * 1.7 * t.toneHz * ts)) / kFs;
            const double ph = 2 * M_PI * off * ts + phi;
            x[i] += cf32((float)(amp * std::cos(ph)), (float)(amp * std::sin(ph)));
        }
    }
    return x;
}

static const MarineVhfChannelRow* row5(const MarineVhfTelemetry& t) {
    for (const auto& r : t.rows) if (r.number == 5 && !r.suffix) return &r;
    return nullptr;
}

int main() {
    // ship talks (0.4 - 1.2 s), the coast station answers (1.8 - 2.8 s), the ship talks again (3.4 - 4.4 s): the ship carrier is still held then
    const std::vector<Tx> txs = {{156.250, 0.4, 1.2, 900}, {160.850, 1.8, 2.8, 1100}, {156.250, 3.4, 4.4, 900}};
    const std::vector<cf32> x = synth(txs, 0.2f, 0.01f, 4.6);
    MarineVhfReceiver rx;
    rx.setSilent(true);
    rx.setCenterHz(kCenter); rx.setSignalOffset(0); rx.configure(kFs); rx.setSignalOffset(0); rx.setCenterHz(kCenter);
    const double probes[] = {2.5, 4.1};
    size_t pi = 0;
    MarineVhfTelemetry snap[2];
    bool got[2] = {false, false};
    const size_t chunk = 32768;
    uint64_t seq = 0;
    for (size_t i = 0; i < x.size(); i += chunk) {
        rx.feed(x.data() + i, std::min(chunk, x.size() - i));
        while (pi < 2 && (double)(i + chunk) / kFs >= probes[pi]) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            got[pi] = rx.telemetry(snap[pi], seq);
            pi++;
        }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    MarineVhfTelemetry fin;
    rx.telemetry(fin, 0);
    for (int k = 0; k < 2; k++) CHECK(got[k], "telemetry at %.1f s", probes[k]);
    if (got[0]) {
        const MarineVhfChannelRow* r = row5(snap[0]);
        CHECK(r != nullptr, "channel 5 is in the plan");
        if (r) CHECK(r->open && std::fabs(r->mhz - 160.850) < 1e-6, "coast answer: open %d on %.4f MHz (want 160.8500)", (int)r->open, r->mhz);
    }
    if (got[1]) {
        const MarineVhfChannelRow* r = row5(snap[1]);
        if (r) CHECK(r->open && std::fabs(r->mhz - 156.250) < 1e-6, "ship again: open %d on %.4f MHz (want 156.2500, the coast carrier is quiet)", (int)r->open, r->mhz);
    }
    bool coast = false, ship = false;
    for (const auto& c : fin.calls) if (c.number == 5) { if (std::fabs(c.mhz - 160.850) < 1e-6) coast = true; if (std::fabs(c.mhz - 156.250) < 1e-6) ship = true; }
    CHECK(coast, "a call on ch 5 at 160.850 MHz is logged");
    CHECK(ship, "a call on ch 5 at 156.250 MHz is logged");
    printf(fails ? "FAILED\n" : "OK\n");
    return fails ? 1 : 0;
}
