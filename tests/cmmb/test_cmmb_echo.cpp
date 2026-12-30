// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CMMB (16-QAM, LDPC 3/4) under echoes and movement: the channel used to be one average over the slot of 25 ms, interpolated in magnitude and
// phase, with the window on the strongest path. Any strong or moving echo stopped it.
#include "dect2/cmmb/cmmb_gen.h"
#include "dect2/cmmb/cmmb_rx.h"
#include "../common/echo.h"
#include <cstdio>
using namespace dect2; using namespace dect2::cmmb;

int main() {
    int fails = 0;
    struct Case { const char* name; std::vector<echo::Path> paths; };
    const Case cases[] = {
        {"no echo", {}},
        {"equal echo at half the cyclic prefix", {{256, 0, 0}}},
        {"-1 dB path at -0.9 of it", {{-460, -1, 0}}},
        {"the same with a phase that spoils the slot information", {{-460, -1, 0, 0.7}}},
        {"-3 dB echo turning at 40 Hz", {{256, -3, 40}}},
        {"-10 dB echo at one and a half prefixes", {{768, -10, 0}}},
        {"-10 dB path as early", {{-768, -10, 0}}},
    };
    SignalConfig sc; sc.rate = 10e6; sc.snrDb = 200; sc.tx.mod = Modulation::Qam16; sc.tx.rate = LdpcRate::ThreeQuarters; sc.tx.rs = RsCode::R224;
    std::vector<cf32> x(5000000); Signal(sc, testPacketSource(1)).generate(x.data(), x.size());
    for (const Case& c : cases) {
        const std::vector<cf32> y = echo::apply(x, c.paths, sc.rate, 18);
        CmmbReceiver rx; rx.configure(sc.rate, 8.0); rx.setConfig(sc.tx); rx.setDecoderThreads(0); rx.setLossless(true);
        long good = 0;
        rx.setPacketCallback([&](const uint8_t* q, size_t n, double) { for (size_t i = 0; i < n; i++) { uint32_t k = 0xFFFFFFFFu; good += checkTestPacket(q + i * 188, 1, &k); } });
        for (size_t i = 0; i < y.size(); i += 50000) rx.feed(&y[i], std::min<size_t>(50000, y.size() - i));
        rx.flush();
        Telemetry t; rx.telemetry(t, 0);
        const bool ok = good > 1000 && t.blocksBad == 0;
        std::printf("%s  %s: %ld good packets, blocks %llu good %llu bad\n", ok ? "ok  " : "FAIL", c.name, good, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad); fails += !ok;
    }
    std::printf(fails ? "cmmb_echo: %d FAILED\n" : "cmmb_echo: all passed\n", fails);
    return fails ? 1 : 0;
}
