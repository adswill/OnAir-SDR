// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-C through a cable with late reflections (up to 4 us) at 10 Msps, with a tuning error and a clock error. The packets carry random bytes: the
// demo programme's stuffing repeats every eight packets, and a long equaliser would learn that instead of the channel.
// Every case has to lock within 1.6 s and then deliver without a damaged packet.
#include "dect2/dvbc/dvbc.h"
#include "dect2/dvbc/dvbc_rx.h"
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>
using namespace dect2;

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    struct Case { int qam; double snr, echoDb, echoUs; };
    const Case cases[] = {{4, 36, 0, 0}, {4, 36, 10, 0.5}, {4, 36, 10, 1.0}, {4, 36, 15, 2.0}, {4, 36, 25, 4.0}, {2, 30, 10, 2.0}, {2, 30, 15, 3.0}};
    int fails = 0;
    for (const Case& c : cases) {
        dvbc::SignalConfig sc;
        sc.qam = c.qam; sc.symbolRate = 6.9e6; sc.sampleRate = 10e6; sc.snrDb = c.snr; sc.cfoHz = 12000; sc.clockPpm = 15; sc.seed = 5;
        sc.echoDb = c.echoDb; sc.echoUs = c.echoUs;
        std::mt19937 rng(9);
        sc.ts = [&rng](uint8_t* p) { for (int k = 0; k < 188; k++) p[k] = (uint8_t)rng(); p[0] = 0x47; p[1] = 1; };
        dvbc::Signal sig(sc);
        DvbcReceiver rx;
        rx.configure(10e6);
        rx.setBlocking(true);
        double lock = -1, t = 0;
        size_t good = 0, bad = 0;
        rx.setPacketCallback([&](const uint8_t* p, size_t n, double) { for (size_t k = 0; k < n; k++) { if (lock < 0) lock = t; (p[188 * k + 1] & 0x80 ? bad : good)++; } });
        std::vector<cf32> b(100000);
        for (int k = 0; k < 180; k++) { sig.generate(b.data(), b.size()); t = (k + 1) * 0.01; rx.feed(b.data(), b.size()); }
        rx.flush();
        const bool ok = lock >= 0 && lock < 1.6 && good > 2000 && bad == 0;
        fails += !ok;
        printf("%s %3d-QAM, %2.0f dB, echo -%2.0f dB at %.1f us: first packet %.2f s, %zu good, %zu damaged\n", ok ? "ok  " : "FAIL", 16 << c.qam, c.snr, c.echoDb, c.echoUs, lock, good, bad);
    }
    printf(fails ? "dvbc_echo: %d FAILED\n" : "dvbc_echo: all passed\n", fails);
    return fails ? 1 : 0;
}
